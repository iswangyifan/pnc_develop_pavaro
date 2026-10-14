/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/primary_driver/primary_driver_model.h"
#include "common/risk/risk_common.h"
#include "common/risk/risk_evidence.h"
#include "common/types/trajectory_point.h"
#include "tasks/risk/platoon/platoon_safety_task.h"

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
  config.platoon_safety.warning_longitudinal_distance_m = 2.0;
  config.platoon_safety.hard_brake_decel_mps2 = 3.0;
  config.platoon_safety.critical_decel_mps2 = 5.0;
  config.platoon_safety.hard_brake_distance_m = 40.0;
  config.platoon_safety.same_direction_heading_deg = 60.0;
  config.platoon_safety.consecutive_frames = 3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.ego_geometry.ego_rear_offset_m = 1.0;
  config.ego_geometry.ego_half_width_m = 1.3;
  config.ego_geometry.ego_front_offset_m = 6.0;
  config.world_model.topic_timeout_sec = 1.0;
  config.lon_brake.decel_gain = 1.0;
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

bool Run(PlatoonSafetyTask* task, Frame* frame) {
  GuardianOutput output;
  return task->Execute(frame, &output);
}

bool RunTimes(PlatoonSafetyTask* task, Frame* frame, int times) {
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
  Frame frame = MakeFollowFrame(20.0, 99990, 21.0, 10.0, 0.0, 0.0, 0,
                                "E2521_2181");
  ExpectTrue(RunTimes(&task, &frame, 3), "mismatched-id soft-gate execute");
  ExpectTrue(AlarmActive(frame), "sole-lead fallback should latch FCW");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 EvidenceTargetId(*evidence) == "E2521_2181",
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

void TestNoPlanningTrajectoryNoHit() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame =
      MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 0.0, false);
  ExpectTrue(RunTimes(&task, &frame, 3), "no-traj execute");
  ExpectTrue(!AlarmActive(frame),
             "without planning trajectory must not hit");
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
  config.risk.critical_confirm_frames = 3;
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
    ExpectTrue(evidence->suggested_action.lon_not_action ==
                   LonNotAction::NONE,
               "lead FCW does not forbid braking");
    ExpectTrue(evidence->severity == RiskSeverity::CRITICAL,
               "early path overlap should grade CRITICAL");
    ExpectTrue(evidence->reason.find("platoon_lead_path_collision") !=
                   std::string::npos,
               "reason tags path collision");
  }
}

void TestOverlapAtT0Critical() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(10.0, 42, 5.0, 10.0, 10.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 1), "overlap execute");
  ExpectTrue(AlarmActive(frame), "t0 body overlap should latch");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "zero path TTC meets the CRITICAL TTC threshold without closing");
}

void TestDivertedPathDoesNotHitWhenGapBeyondNearOr() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 21 - 6 - 5 = 10 m > warning_longitudinal_distance 2 m.
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 0.0,
                                true, 4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "diverted-path execute");
  ExpectTrue(!AlarmActive(frame),
             "laterally cleared path with gap>2m must not alarm");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "no evidence when path misses and gap beyond near OR");
}

void TestCloseGapOrLatchesWithoutPathHit() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 8.5 - 6 - 2 = 0.5 m < 2 m; planning diverted so path body misses.
  Frame frame = MakeFollowFrame(5.0, 42, 8.5, 4.0, 0.0, 0.0, 2, "", 0.0, true,
                                4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap OR execute");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "bumper gap <2m must latch even when path misses");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->reason.find("platoon_lead_close_gap") !=
                     std::string::npos,
             "close-gap OR tags platoon_lead_close_gap");
}

void TestPlanningStopBehindStoppedLeadDoesNotHit() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // Frame-198 style: ego ~4.6 m/s, planning stops at ~4 m; stopped lead rear
  // is still ~16 m ahead (gap >> 2 m). Coasting would overlap inside 3 s;
  // planning v/t must not, and near-gap OR stays off.
  Frame frame = MakeFollowFrame(4.63, 42, 22.74, 13.0, 0.0, 0.0, 2, "", 0.0,
                                false);
  FillStoppingPlanningPath(&frame, 4.63, 4.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "planning-stop execute");
  ExpectTrue(!AlarmActive(frame),
             "planning that stops short of a far stopped lead must not alarm");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "planning stop-behind-lead must not write PLATOON_LEAD_FCW");
}

void TestCloseGapOrWithPlanningStopShort() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 9.0 - 6 - 1.5 = 1.5 m < 2 m; planning stops at 1 m so tractor
  // front≈7.0 stays behind lead rear≈7.5 (path miss, gap OR still hits).
  Frame frame =
      MakeFollowFrame(4.0, 42, 9.0, 3.0, 0.0, 0.0, 2, "", 0.0, false);
  FillStoppingPlanningPath(&frame, 4.0, 1.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap planning-stop execute");
  ExpectTrue(AlarmActive(frame),
             "gap <2m OR must latch even when planning stops short");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->reason.find("platoon_lead_close_gap") !=
                     std::string::npos,
             "planning-stop close gap tags platoon_lead_close_gap");
}

void TestLowDecelTtcRaisesImminent() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈2s, stopped lead, gap≈10 m → a_req with d_s(v_rel) stays below 3.
  Frame frame = MakeFollowFrame(5.0, 42, 21.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "close-gap execute");
  ExpectTrue(AlarmActive(frame), "late path overlap within horizon should hit");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "TTC near 2s raises IMMINENT even with small required deceleration");
}

void TestLaterTtcLowDecelRaisesImminent() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈2.4s, closing 10 m/s. Avoidance a_req with speed-based d_s stays below 3.
  Frame frame = MakeFollowFrame(20.0, 42, 35.0, 10.0, 10.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "late-ttc execute");
  ExpectTrue(AlarmActive(frame), "path hit within horizon still latches");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::IMMINENT,
             "TTC below imminent threshold raises IMMINENT with modest deceleration");
}

void TestImminentWhenTtcAndDecel() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈1.2s and stopped lead: both critical TTC and decel can trigger.
  Frame frame = MakeFollowFrame(20.0, 42, 35.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "imm-and-decel execute");
  ExpectTrue(AlarmActive(frame), "path hit should latch");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "ttc below warning and required decel >= 5 grades CRITICAL");
}

void TestUrgentCollisionBypassesDistanceGate() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // path_ttc≈1.4s, high decel, but path_s≈42 > hard_brake_distance 40.
  Frame frame = MakeFollowFrame(30.0, 42, 53.0, 10.0, 0.0, 0.0);
  ExpectTrue(RunTimes(&task, &frame, 3), "far-hard-brake execute");
  ExpectTrue(AlarmActive(frame), "evaluated urgent path hit still latches");
  const auto* evidence = FirstPlatoonLeadEvidence(frame);
  ExpectTrue(evidence != nullptr &&
                 evidence->severity == RiskSeverity::CRITICAL,
             "evaluated urgent collision bypasses the fixed distance gate");
}

void TestMismatchedFollowIdDoesNotFallbackWhenStrict() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "99");
  ExpectTrue(RunTimes(&task, &frame, 3), "mismatched id execute");
  ExpectTrue(!AlarmActive(frame),
             "strict gate should not sole-lead fallback");
}

void TestLatGateRejectsAdjacentLaneLead() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(20.0, 42, 21.0, 10.0, 0.0, 0.0, 2, "", 2.6);
  ExpectTrue(RunTimes(&task, &frame, 3), "lat-gate-reject execute");
  ExpectTrue(!AlarmActive(frame), "|y|=2.6m must skip lead FCW");
  ExpectTrue(FirstPlatoonLeadEvidence(frame) == nullptr,
             "|y|>2.5m must not write FRONT_VEHICLE");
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
  frame.mutable_safety_codriver_model()->alarms.front_veh_collision_warn.active =
      true;
  frame.mutable_safety_codriver_model()->alarms.front_warn.active = true;
  ExpectTrue(Run(&task, &frame), "pre-set alarm execute");
  ExpectTrue(AlarmActive(frame) && FrontWarnActive(frame),
             "platoon must not clear OD FCW already set this frame");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSkipsWhenNotInFollowContext();
  deepway::safety_guardian::TestAllowsWhenIptsGateDisabled();
  deepway::safety_guardian::TestMismatchedIdFallsBackWhenIptsGateDisabled();
  deepway::safety_guardian::TestSkipsWhenLeadMissing();
  deepway::safety_guardian::TestSkipsWhenDisabled();
  deepway::safety_guardian::TestFarSameSpeedNoHit();
  deepway::safety_guardian::TestNoPlanningTrajectoryNoHit();
  deepway::safety_guardian::TestOppositeHeadingDoesNotAlarm();
  deepway::safety_guardian::TestSkipsWhenEgoSpeedNotAboveMin();
  deepway::safety_guardian::TestPathCollisionLatchesAfterThreeFrames();
  deepway::safety_guardian::TestOverlapAtT0Critical();
  deepway::safety_guardian::TestDivertedPathDoesNotHitWhenGapBeyondNearOr();
  deepway::safety_guardian::TestCloseGapOrLatchesWithoutPathHit();
  deepway::safety_guardian::TestPlanningStopBehindStoppedLeadDoesNotHit();
  deepway::safety_guardian::TestCloseGapOrWithPlanningStopShort();
  deepway::safety_guardian::TestLowDecelTtcRaisesImminent();
  deepway::safety_guardian::TestLaterTtcLowDecelRaisesImminent();
  deepway::safety_guardian::TestImminentWhenTtcAndDecel();
  deepway::safety_guardian::TestUrgentCollisionBypassesDistanceGate();
  deepway::safety_guardian::TestMismatchedFollowIdDoesNotFallbackWhenStrict();
  deepway::safety_guardian::TestLatGateRejectsAdjacentLaneLead();
  deepway::safety_guardian::TestLatGateAllowsLeadInsideHalfWidthBand();
  deepway::safety_guardian::TestDoesNotClearExistingFrontAlarm();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " platoon safety task tests failed." << std::endl;
    return 1;
  }
  return 0;
}
