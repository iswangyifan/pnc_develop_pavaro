/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/ego/ego_predicted_trajectory_builder.h"
#include "common/ego/planning_path_collision.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_common.h"
#include "common/risk/lon_brake_decel.h"
#include "common/risk/risk_evidence.h"
#include "common/types/trajectory_point.h"
#include "tasks/builders/ego_region_map_task.h"
#include "tasks/risk/collision/front_vehicle_collision_alarm_task.h"
#include "tasks/risk/collision/prediction_obstacle_collision_task.h"
#include "tasks/risk/platoon/platoon_safety_task.h"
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

std::shared_ptr<DependencyInjector> MakeInjector(
    const SafetyGuardianConfig& config) {
  auto injector = std::make_shared<DependencyInjector>();
  injector->internal()->Init();
  injector->internal()->set_config(config);
  return injector;
}

SafetyGuardianConfig MakeConfig() {
  SafetyGuardianConfig config;
  config.platoon_safety.enabled = true;
  config.platoon_safety.require_follow_ipts_mode = true;
  config.platoon_safety.warning_ttc_sec = 3.0;
  config.platoon_safety.imminent_ttc_sec = 2.0;
  config.platoon_safety.hard_brake_decel_mps2 = 3.0;
  config.platoon_safety.hard_brake_distance_m = 40.0;
  config.platoon_safety.same_direction_heading_deg = 60.0;
  config.platoon_safety.consecutive_frames = 3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.world_model.topic_timeout_sec = 1.0;
  config.lon_brake.decel_gain = 1.0;
  config.prediction_obstacle_collision.max_consider_distance_m = 100.0;
  return config;
}

void AddLead(InputSnapshot* input, int32_t id, double center_x, double center_y,
             double length, double speed, double accelerate,
             double heading = 0.0) {
  input->lead_vehicles.received = true;
  input->lead_vehicles.last_receive_time_sec = 1.0;
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(center_x);
  lead->mutable_position()->set_y(center_y);
  lead->mutable_position()->set_theta(heading);
  lead->set_length(length);
  lead->set_width(2.5);
  lead->set_speed(speed);
  lead->set_accelerate(accelerate);
  lead->set_message_source(1);
}

void RefreshEgoPrediction(Frame* frame) {
  const auto config = MakeConfig();
  auto* ego = frame->mutable_ego_model();
  EgoLongitudinalMotionEstimate motion;
  motion.valid = true;
  motion.speed_mps = ego->SpeedMpsOr(0.0);
  BuildEgoPredictedTrajectory(
      *ego, frame->primary_driver_model().QueryPlanningTrajectory(), motion,
      config.ego_predicted_trajectory, config.ego_geometry,
      config.ego_geometry.trailer, &ego->ego_predicted_trajectory);
  ego->planning_ego_predicted_trajectory = ego->ego_predicted_trajectory;
  frame->mutable_world_model()->valid = true;
  EgoRegionMapTask regions(MakeInjector(config));
  GuardianOutput output;
  regions.Execute(frame, &output);
}

void FillEgoPath(Frame* frame, double speed_mps, double lateral_y = 0.0,
                 double horizon_sec = 3.0, double dt = 0.1) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_control_adjusted_planning_trajectory = true;
  primary->control_adjusted_planning_trajectory.clear();
  for (double t = 0.0; t <= horizon_sec + 1.0e-9; t += dt) {
    WorldModelTrajectoryPoint point;
    point.relative_time = t;
    point.s = speed_mps * t;
    point.x = speed_mps * t;
    point.y = lateral_y;
    point.theta = 0.0;
    point.v = speed_mps;
    primary->control_adjusted_planning_trajectory.push_back(point);
  }
  RefreshEgoPrediction(frame);
}

// Constant-decel stop at stop_s; remaining horizon holds the stop pose.
void FillStoppingPlanningPath(Frame* frame, double v0, double stop_s,
                              double horizon_sec = 3.0, double dt = 0.1) {
  auto* primary = frame->mutable_primary_driver_model();
  primary->has_control_adjusted_planning_trajectory = true;
  primary->control_adjusted_planning_trajectory.clear();
  const double a =
      (stop_s > 1.0e-6 && v0 > 1.0e-6) ? -(v0 * v0) / (2.0 * stop_s) : 0.0;
  const double t_stop = (a < -1.0e-9) ? v0 / -a : horizon_sec;
  for (double t = 0.0; t <= horizon_sec + 1.0e-9; t += dt) {
    WorldModelTrajectoryPoint point;
    point.relative_time = t;
    if (t <= t_stop) {
      point.s = v0 * t + 0.5 * a * t * t;
      point.v = std::max(0.0, v0 + a * t);
      point.a = a;
    } else {
      point.s = stop_s;
      point.v = 0.0;
      point.a = 0.0;
    }
    point.x = point.s;
    point.y = 0.0;
    point.theta = 0.0;
    primary->control_adjusted_planning_trajectory.push_back(point);
  }
  RefreshEgoPrediction(frame);
}

Frame MakeFollowFrame(double ego_speed_mps, int32_t lead_id, double center_x,
                      double length, double lead_speed, double lead_accel,
                      uint32_t ipts_function_mode = 2,
                      const std::string& follow_vehicle_id = "",
                      double lead_y = 0.0, bool fill_path = true,
                      double path_lateral_y = 0.0, double lead_heading = 0.0) {
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.follow_vehicle_id =
      follow_vehicle_id.empty() ? std::to_string(lead_id) : follow_vehicle_id;
  input.planning_snapshot.ipts_function_mode = ipts_function_mode;
  input.planning_snapshot.is_in_same_lane = true;
  input.planning_snapshot.find_valid_leading_vehicle = true;
  AddLead(&input, lead_id, center_x, lead_y, length, lead_speed, lead_accel,
          lead_heading);

  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = ego_speed_mps;
  ego->state.loc_heading = 0.0;
  if (fill_path) {
    FillEgoPath(&frame, ego_speed_mps, path_lateral_y);
  }
  return frame;
}

const RiskEvidence* FirstPlatoonLeadEvidence(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == RiskType::PLATOON_LEAD_FCW) {
      return &evidence;
    }
  }
  return nullptr;
}

bool AlarmActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.front_veh_collision_warn.active;
}

bool FrontWarnActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.front_warn.active;
}

bool Run(Task* task, Frame* frame) {
  GuardianOutput output;
  return task->Execute(frame, &output);
}

bool RunTimes(Task* task, Frame* frame, int times) {
  for (int i = 0; i < times; ++i) {
    if (!Run(task, frame)) {
      return false;
    }
  }
  return true;
}

void TestSkipsWhenNotInFollowContext() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.require_follow_ipts_mode = true;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 1);
  ExpectTrue(RunTimes(&task, &frame, 3), "non-follow execute");
  ExpectTrue(!AlarmActive(frame), "lane-cruise should not set FCW alarm");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "lane-cruise should not write FRONT_VEHICLE evidence");
}

void TestAllowsWhenIptsGateDisabled() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.require_follow_ipts_mode = false;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 0);
  ExpectTrue(RunTimes(&task, &frame, 3), "ipts-gate-off execute");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "soft IPTS gate should latch FCW alarms");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr, "soft IPTS gate should write evidence");
}

void TestMismatchedIdFallsBackWhenIptsGateDisabled() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.require_follow_ipts_mode = false;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame =
      MakeFollowFrame(20.0, 99990, 21.0, 10.0, 0.0, 0.0, 0, "E2521_2181");
  ExpectTrue(RunTimes(&task, &frame, 3), "mismatched-id soft-gate execute");
  ExpectTrue(AlarmActive(frame), "sole-lead fallback should latch FCW");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr && EvidenceTargetId(*evidence) == "E2521_2181",
             "soft-gate evidence keeps planning follow id");
}

void TestSkipsWhenLeadMissing() {
  SafetyGuardianConfig config = MakeConfig();
  PlatoonSafetyTask task(MakeInjector(config));
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.follow_vehicle_id = "42";
  input.planning_snapshot.ipts_function_mode = 2;
  input.lead_vehicles.received = true;
  input.lead_vehicles.last_receive_time_sec = 1.0;
  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 20.0;
  ego->state.loc_heading = 0.0;
  FillEgoPath(&frame, 20.0);

  ExpectTrue(RunTimes(&task, &frame, 3), "missing lead execute");
  ExpectTrue(!AlarmActive(frame), "missing lead should not set alarm");
}

void TestSkipsWhenDisabled() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.enabled = false;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "disabled execute");
  ExpectTrue(!AlarmActive(frame), "disabled task should not set alarm");
}

void TestFarSameSpeedNoHit() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(10.0, 42, 31.0, 10.0, 10.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "far gap execute");
  ExpectTrue(!AlarmActive(frame), "far same-speed lead should not hit");
}

void TestNoPlanningTrajectoryStillBrakesByDeceleration() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame =
      MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 0.0, false);
  ExpectTrue(RunTimes(&task, &frame, 3), "no-traj execute");
  ExpectTrue(AlarmActive(frame),
             "required-deceleration entry must work without planning");
}

void TestOppositeHeadingDoesNotAlarm() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // Same colliding geometry as the latch test, but lead heading = π.
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 0.0,
                                true, 0.0, M_PI);
  ExpectTrue(RunTimes(&task, &frame, 3), "opposite-heading execute");
  ExpectTrue(!AlarmActive(frame),
             "opposite heading must skip WARNING/IMM/CRIT");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "opposite heading must not write FRONT_VEHICLE");
}

void TestSkipsWhenEgoSpeedNotAboveMin() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(0.2, 42, 21.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "stopped ego execute");
  ExpectTrue(!AlarmActive(frame),
             "ego speed at min_ego_speed_mps should not latch lead FCW");
}

void TestPathCollisionLatchesAfterThreeFrames() {
  auto config = MakeConfig();
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0);
  ExpectTrue(Run(&task, &frame), "path frame1");
  ExpectTrue(!AlarmActive(frame), "needs 3 consecutive frames");
  ExpectTrue(Run(&task, &frame), "path frame2");
  ExpectTrue(!AlarmActive(frame), "still holding");
  ExpectTrue(Run(&task, &frame), "path frame3");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "third frame latches FCW alarms");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr, "latched FCW should write CLASSIFIED");
  if (evidence != nullptr) {
    ExpectTrue(evidence->type == RiskType::PLATOON_LEAD_FCW,
               "type is PLATOON_LEAD_FCW");
    ExpectTrue(EvidenceDirection(*evidence) == RiskDirection::FRONT,
               "direction FRONT");
    ExpectTrue(evidence->suggested_action.lon_not_action == LonNotAction::NONE,
               "lead FCW does not forbid braking");
    ExpectTrue(evidence->severity == RiskSeverity::IMMINENT,
               "early path overlap should grade IMMINENT");
    ExpectTrue(
        evidence->reason.find("platoon_lead_collision") != std::string::npos,
        "reason tags path collision");
  }
}

void TestOverlapAtT0Imminent() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(10.0, 42, 10.9, 10.0, 10.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "overlap execute");
  ExpectTrue(AlarmActive(frame), "t0 body overlap should latch");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "zero path TTC meets the IMMINENT TTC threshold without closing");
}

void TestDivertedPathDoesNotHitWhenGapBeyondNearOr() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 21 - 6 - 5 = 10 m > d_s; path misses → no corridor TTC / corridor_ds.
  Frame frame =
      MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 0.0, true, 4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "diverted-path execute");
  ExpectTrue(!AlarmActive(frame),
             "laterally cleared path with gap above d_s must not alarm");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "no evidence when path misses and gap is outside d_s");
}

void TestCloseGapWithoutCollisionTrajectory() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 8.5 - 6 - 2 = 0.5 m < d_s: corridor_ds without a collision trajectory.
  Frame frame = MakeFollowFrame(5.0, 42, 8.5, 4.0, 0.0, 0.0, 2, "", 0.0, false);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap OR execute");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "bumper gap inside d_s must latch even when path misses");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->reason.find("corridor_ds") != std::string::npos,
             "close-gap OR tags platoon_lead_close_gap");
}

void TestPlanningStopDoesNotHideMeasuredMotionRisk() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // Frame-198 style: ego ~4.6 m/s, planning stops at ~4 m; stopped lead rear
  // is still ~16 m ahead (gap >> d_s). Measured-motion prediction must
  // detect overlap inside 3 s even though the planning trajectory stops.
  Frame frame =
      MakeFollowFrame(4.63, 42, 22.74, 13.0, 0.0, 0.0, 2, "", 0.0, false);
  FillStoppingPlanningPath(&frame, 4.63, 4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "planning-stop execute");
  ExpectTrue(AlarmActive(frame),
             "measured ego motion must detect collision despite planning stop");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) != nullptr,
             "planning stop must not mask lead risk evidence");
}

void TestCloseGapOrWithPlanningStopShort() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 8.9 - 6 - 1.5 = 1.4m < lead d_s=2-0.5m; planning stops at 1m,
  // so tractor front≈7.0 stays behind lead rear≈7.4 (gap OR still hits).
  Frame frame = MakeFollowFrame(4.0, 42, 8.9, 3.0, 0.0, 0.0, 2, "", 0.0, false);
  FillStoppingPlanningPath(&frame, 4.0, 1.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap planning-stop execute");
  ExpectTrue(AlarmActive(frame),
             "gap below effective lead safety distance must latch despite plan stop");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->reason.find("corridor_ds") != std::string::npos,
             "planning-stop close gap uses the shared safety-distance gate");
}

void TestLowDecelTtcRaisesImminent() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈2s, stopped lead, gap≈10 m → a_req with d_s(v_rel) stays below 3.
  Frame frame = MakeFollowFrame(5.0, 42, 21.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap execute");
  ExpectTrue(AlarmActive(frame), "late path overlap within horizon should hit");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "TTC near 2s raises IMMINENT even with small required deceleration");
}

void TestLaterTtcLowDecelStaysWarning() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈2.4s: above imminent 2.0, below warning 3.0; a_req stays below 3.
  Frame frame = MakeFollowFrame(20.0, 42, 35.0, 10.0, 10.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "late-ttc execute");
  ExpectTrue(AlarmActive(frame), "path hit within warning TTC still latches");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::WARNING,
      "TTC between imminent and warning stays WARNING when req is modest");
}

void TestImminentWhenTtcAndDecel() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈1.2s and stopped lead: both critical TTC and decel can trigger.
  Frame frame = MakeFollowFrame(20.0, 42, 35.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "imm-and-decel execute");
  ExpectTrue(AlarmActive(frame), "path hit should latch");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "ttc below warning and required decel grades IMMINENT");
}

void TestUrgentCollisionBypassesDistanceGate() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈1.4s, high decel, but path_s≈42 > hard_brake_distance 40.
  Frame frame = MakeFollowFrame(30.0, 42, 53.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "far-hard-brake execute");
  ExpectTrue(AlarmActive(frame), "evaluated urgent path hit still latches");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity == RiskSeverity::IMMINENT,
      "evaluated urgent collision bypasses the fixed distance gate");
}

void TestMismatchedFollowIdDoesNotFallbackWhenStrict() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "99");
  ExpectTrue(RunTimes(&task, &frame, 3), "mismatched id execute");
  ExpectTrue(!AlarmActive(frame), "strict gate should not sole-lead fallback");
}

void TestAdjacentLeadOutsideCollisionBandDoesNotHit() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "lat-gate-reject execute");
  ExpectTrue(!AlarmActive(frame),
             "adjacent lead outside the shared collision band must not alarm");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "clear adjacent lead must not write front risk evidence");
}

void TestLatGateAllowsLeadInsideHalfWidthBand() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 2.4);
  ExpectTrue(RunTimes(&task, &frame, 3), "lat-gate-allow execute");
  ExpectTrue(AlarmActive(frame), "|y|=2.4m still evaluates path collision");
}

void TestDoesNotClearExistingFrontAlarm() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.require_follow_ipts_mode = true;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "99");
  frame.mutable_safety_codriver_model()
      ->alarms.front_veh_collision_warn.active = true;
  frame.mutable_safety_codriver_model()->alarms.front_warn.active = true;
  ExpectTrue(Run(&task, &frame), "pre-set alarm execute");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "platoon must not clear OD FCW already set this frame");
}

void TestStoppedPlanningWithinSafetyDistance() {
  auto config = MakeConfig();
  config.lon_brake.safety_dist_m = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
  config.platoon_safety.consecutive_frames = 2;
  PlatoonSafetyTask task(MakeInjector(config));
  // Past stopping geometry must not hide gap 2.38m < lead d_s=3-0.5m.
  Frame frame = MakeFollowFrame(0.52, 99990, 13.38, 10.0, 0.0, 0.0);
  auto* primary = frame.mutable_primary_driver_model();
  for (auto& point : primary->control_adjusted_planning_trajectory) {
    point.x = -1.7;
    point.s = 0.0;
    point.v = 0.0;
  }
  RefreshEgoPrediction(&frame);
  // Real frames also carry history ending near the current pose. A past
  // stopping point must not be stitched back onto that history as future.
  auto* world = frame.mutable_world_model();
  world->has_ego_history_path = true;
  world->ego_history_path.valid = true;
  for (int i = 0; i <= 20; ++i) {
    WorldModelHistoryPoint point;
    point.x = -4.0 + i * 0.2;
    world->ego_history_path.points.push_back(point);
  }
  ExpectTrue(RunTimes(&task, &frame, 2), "2.38m stopped-planning execute");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(
      evidence != nullptr && evidence->severity >= RiskSeverity::IMMINENT,
      "gap below safety distance triggers before the old 2m gate");
}

void TestLeadReducedSafetyDistance() {
  auto config = MakeConfig();
  config.lon_brake.safety_dist_m = {3.0, 3.0, 3.0, 3.0, 4.0, 4.5};
  config.platoon_safety.consecutive_frames = 2;
  config.classified_risk.front_vehicle_collision.consecutive_frames = 2;
  for (double gap : {3.0, 2.75, 2.51, 2.49, 1.4}) {
    PlatoonSafetyTask task(MakeInjector(config));
    // Slow enough that actual collision TTC and required decel cannot trigger
    // early; isolate the current-distance entry and grade at d_s - 0.5m.
    Frame lead = MakeFollowFrame(0.25, 42, 11.0 + gap, 10.0, 0.0, 0.0);
    ExpectTrue(RunTimes(&task, &lead, 2), "reduced lead safety gap executes");
    const auto* lead_evidence = FirstPlatoonLeadEvidence(lead);
    ExpectTrue((lead_evidence != nullptr) == (gap < 2.5),
               "lead keeps primary 3m stop clear and enters below 2.5m");
    if (gap == 1.4) {
      ExpectTrue(lead_evidence != nullptr &&
                     lead_evidence->severity == RiskSeverity::IMMINENT,
                 "lead IMMINENT distance also uses the reduced safety gap");
    }

    Frame ordinary = lead;
    auto* model = ordinary.mutable_safety_codriver_model();
    model->risk_ledger = {};
    model->alarms = {};
    auto& obstacle =
        ordinary.mutable_world_model()->processed_prediction_obstacles.back();
    obstacle.is_platoon_lead = false;
    obstacle.is_debug_obstacle = 1;
    obstacle.fusion_state = 6;
    FrontVehicleCollisionAlarmTask risk(MakeInjector(config));
    ExpectTrue(RunTimes(&risk, &ordinary, 2), "ordinary safety gap executes");
    const RiskEvidence* ordinary_evidence = nullptr;
    for (const auto& evidence :
         ordinary.safety_codriver_model().risk_ledger.evidences()) {
      if (evidence.type == RiskType::FRONT_VEHICLE) {
        ordinary_evidence = &evidence;
      }
    }
    if (gap != 3.0) {
      ExpectTrue(ordinary_evidence != nullptr,
                 "ordinary vehicle retains the original 3m safety gap");
    }
    if (gap == 1.4) {
      ExpectTrue(ordinary_evidence != nullptr &&
                     ordinary_evidence->severity == RiskSeverity::IMMINENT,
                 "ordinary IMMINENT distance retains the original safety gap");
    }
  }
  ExpectTrue(LonBrakeSafetyDistM(50.0 / 3.6, {0.0, 40.0, 60.0}, {3.0, 3.0, 4.0},
                                 true) == 3.0 &&
                 LonBrakeSafetyDistM(0.0, {0.0}, {0.3}, true) == 0.0,
             "lead subtracts 0.5m after interpolation and never goes negative");
}

void TestProvidedLeadAccelerationAndOrdinaryRiskParity() {
  auto config = MakeConfig();
  config.platoon_safety.consecutive_frames = 1;
  config.classified_risk.front_vehicle_collision.consecutive_frames = 1;
  config.classified_risk.front_vehicle_collision.ttc_sec =
      config.platoon_safety.warning_ttc_sec;
  config.classified_risk.front_vehicle_collision.hard_brake_distance_m =
      config.platoon_safety.hard_brake_distance_m;
  // Same-speed leader braking at -4: no collision needed for decel entry.
  // The lead stops within 3.1m, so only a ~4m gap still needs over 3 m/s^2
  // (at the former 10m gap the ego needs under 2 m/s^2).
  Frame lead_frame = MakeFollowFrame(5.0, 42, 15.0, 10.0, 5.0, -4.0);
  PlatoonSafetyTask task(MakeInjector(config));
  ExpectTrue(Run(&task, &lead_frame), "provided acceleration execute");
  const auto* lead_evidence = FirstPlatoonLeadEvidence(lead_frame);
  ExpectTrue(lead_evidence != nullptr &&
                 lead_evidence->severity >= RiskSeverity::IMMINENT,
             "provided lead braking independently raises imminent risk");
  const auto& lead =
      lead_frame.world_model().processed_prediction_obstacles.back();
  ExpectTrue(lead.has_acceleration && std::abs(lead.ax + 4.0) < 1e-9 &&
                 !lead.speed_accel_filter.valid,
             "raw lead acceleration remains valid and bypasses estimator");
  ExpectTrue(
      lead.lon_ca_active && !lead.collision_prediction_trajectories.empty() &&
          lead.collision_prediction_trajectories.front().points.back().v == 0.0,
      "lead braking prediction stops without reversing");
  // Exercise the ordinary collision task and front-vehicle task with the same
  // geometry and measured motion, replacing only target origin/identity.
  Frame ordinary = lead_frame;
  auto* model = ordinary.mutable_safety_codriver_model();
  model->risk_ledger = {};
  model->alarms = {};
  auto& obstacle =
      ordinary.mutable_world_model()->processed_prediction_obstacles.back();
  obstacle.is_platoon_lead = false;
  obstacle.is_debug_obstacle = 1;
  obstacle.fusion_state = 6;
  PredictionObstacleCollisionTask collision(MakeInjector(config));
  FrontVehicleCollisionAlarmTask risk(MakeInjector(config));
  GuardianOutput output;
  ExpectTrue(
      collision.Execute(&ordinary, &output) && risk.Execute(&ordinary, &output),
      "ordinary vehicle shared pipeline execute");
  const auto& ordinary_collision = obstacle.collision_info;
  ExpectTrue(
      lead.collision_info.has_collision == ordinary_collision.has_collision &&
          lead.collision_info.contact_region ==
              ordinary_collision.contact_region &&
          std::abs(lead.collision_info.ttc_sec - ordinary_collision.ttc_sec) <
              1e-9,
      "lead and ordinary vehicle use the same collision TTC and contact");
  const RiskEvidence* ordinary_evidence = nullptr;
  for (const auto& evidence :
       ordinary.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.type == RiskType::FRONT_VEHICLE) ordinary_evidence = &evidence;
  }
  ExpectTrue(lead_evidence != nullptr && ordinary_evidence != nullptr &&
                 lead_evidence->severity == ordinary_evidence->severity,
             "lead and ordinary vehicle have the same risk grade");
  if (lead_evidence != nullptr && ordinary_evidence != nullptr) {
    const auto* left =
        std::get_if<ObstacleCollisionDetails>(&lead_evidence->details);
    const auto* right =
        std::get_if<ObstacleCollisionDetails>(&ordinary_evidence->details);
    // Same formula; the lead's d_s is 0.5m shorter, which only adds stop room.
    ExpectTrue(
        left != nullptr && right != nullptr && left->req_decel_mps2 >= 3.0 &&
            left->req_decel_mps2 < right->req_decel_mps2,
        "lead and ordinary vehicle share required deceleration up to lead d_s");
  }
}

void TestLeadParticipatesInResponseCollisionAndStopHold() {
  auto config = MakeConfig();
  config.platoon_safety.require_follow_ipts_mode = false;
  config.platoon_safety.consecutive_frames = 1;
  auto injector = MakeInjector(config);
  PlatoonSafetyTask task(injector);
  Frame frame = MakeFollowFrame(5.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "E2521_1455");
  ExpectTrue(Run(&task, &frame), "response-query lead execute");
  const auto& collision = EvaluatePlanningPathCollision(frame, config);
  ExpectTrue(collision.has_imminent_collision && !collision.targets.empty() &&
                 collision.targets.front().obstacle_id == 42,
             "planning-clear includes the normalized lead collision target");
  GuardianOutput output;
  output.decelerate_isvalid = true;
  output.decelerate = -2.0;
  auto* selected = frame.mutable_safety_codriver_model()
                       ->action_workspace.mutable_selected_trajectory();
  selected->valid = true;
  selected->type = ResponseTrajectoryType::BRAKE;
  injector->internal()->set_search_fsm_state(SearchFsmState::ACTIVE);
  RecordForwardBrakeForStopHold(frame, output, injector->internal().get());
  const auto& hold = injector->internal()->forward_stop_hold;
  ExpectTrue(hold.armed && EvidenceTargetId(hold.evidence) == "E2521_1455",
             "lead braking arms the ordinary stop hold with external identity");
}

void TestInvalidLeadAccelerationIsNotValidZero() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(5.0, 42, 31.0, 10.0, 5.0, -99.0);
  ExpectTrue(Run(&task, &frame), "invalid lead acceleration execute");
  const auto& lead = frame.world_model().processed_prediction_obstacles.back();
  ExpectTrue(!lead.has_acceleration && !lead.speed_accel_filter.valid &&
                 lead.ax == 0.0 && !lead.lon_ca_active,
             "invalid upstream acceleration stays invalid without fitting");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

TEST(platoon_safety_task_unit_test, TestSkipsWhenNotInFollowContext) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenNotInFollowContext();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestAllowsWhenIptsGateDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAllowsWhenIptsGateDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestMismatchedIdFallsBackWhenIptsGateDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMismatchedIdFallsBackWhenIptsGateDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestSkipsWhenLeadMissing) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenLeadMissing();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestSkipsWhenDisabled) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenDisabled();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestFarSameSpeedNoHit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestFarSameSpeedNoHit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestNoPlanningTrajectoryStillBrakesByDeceleration) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestNoPlanningTrajectoryStillBrakesByDeceleration();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestOppositeHeadingDoesNotAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOppositeHeadingDoesNotAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestSkipsWhenEgoSpeedNotAboveMin) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestPathCollisionLatchesAfterThreeFrames) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPathCollisionLatchesAfterThreeFrames();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestOverlapAtT0Imminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestOverlapAtT0Imminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestDivertedPathDoesNotHitWhenGapBeyondNearOr) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDivertedPathDoesNotHitWhenGapBeyondNearOr();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestCloseGapWithoutCollisionTrajectory) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCloseGapWithoutCollisionTrajectory();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestPlanningStopDoesNotHideMeasuredMotionRisk) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestPlanningStopDoesNotHideMeasuredMotionRisk();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestCloseGapOrWithPlanningStopShort) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestCloseGapOrWithPlanningStopShort();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestLowDecelTtcRaisesImminent) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLowDecelTtcRaisesImminent();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestLaterTtcLowDecelStaysWarning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLaterTtcLowDecelStaysWarning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestImminentWhenTtcAndDecel) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestImminentWhenTtcAndDecel();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestUrgentCollisionBypassesDistanceGate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestUrgentCollisionBypassesDistanceGate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestMismatchedFollowIdDoesNotFallbackWhenStrict) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMismatchedFollowIdDoesNotFallbackWhenStrict();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestAdjacentLeadOutsideCollisionBandDoesNotHit) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestAdjacentLeadOutsideCollisionBandDoesNotHit();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestLatGateAllowsLeadInsideHalfWidthBand) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLatGateAllowsLeadInsideHalfWidthBand();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestDoesNotClearExistingFrontAlarm) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDoesNotClearExistingFrontAlarm();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestStoppedPlanningWithinSafetyDistance) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestStoppedPlanningWithinSafetyDistance();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestLeadReducedSafetyDistance) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadReducedSafetyDistance();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestProvidedLeadAccelerationAndOrdinaryRiskParity) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestProvidedLeadAccelerationAndOrdinaryRiskParity();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestInvalidLeadAccelerationIsNotValidZero) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInvalidLeadAccelerationIsNotValidZero();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(platoon_safety_task_unit_test, TestLeadParticipatesInResponseCollisionAndStopHold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestLeadParticipatesInResponseCollisionAndStopHold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

