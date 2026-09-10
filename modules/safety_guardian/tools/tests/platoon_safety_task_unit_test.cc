/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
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
  config.platoon_safety.warning_thw_sec = 0.8;
  config.platoon_safety.imminent_thw_sec = 0.5;
  config.platoon_safety.critical_thw_sec = 0.3;
  config.platoon_safety.warning_ttc_sec = 4.0;
  config.platoon_safety.imminent_ttc_sec = 2.0;
  config.platoon_safety.critical_ttc_sec = 1.0;
  config.platoon_safety.warning_distance_m = 12.0;
  config.platoon_safety.imminent_distance_m = 8.0;
  config.platoon_safety.critical_distance_m = 4.0;
  config.platoon_safety.min_closing_speed_mps = 0.2;
  config.platoon_safety.imminent_decelerate_mps2 = -2.0;
  config.platoon_safety.critical_decelerate_mps2 = -4.0;
  config.prediction_obstacle_collision.ego_front_offset_m = 6.0;
  config.world_model.topic_timeout_sec = 1.0;
  return config;
}

void AddLead(InputSnapshot* input, int32_t id, double center_x, double length,
             double speed, double accelerate) {
  input->lead_vehicles.received = true;
  input->lead_vehicles.last_receive_time_sec = 1.0;
  auto* lead = input->lead_vehicles_snapshot.add_lead_vehicles();
  lead->set_id(id);
  lead->mutable_position()->set_x(center_x);
  lead->mutable_position()->set_y(0.0);
  lead->mutable_position()->set_theta(0.0);
  lead->set_length(length);
  lead->set_speed(speed);
  lead->set_accelerate(accelerate);
  lead->set_message_source(1);
}

Frame MakeFollowFrame(double ego_speed_mps, int32_t lead_id, double center_x,
                      double length, double lead_speed, double lead_accel,
                      uint32_t ipts_function_mode = 2,
                      bool is_in_same_lane = true,
                      const std::string& follow_vehicle_id = "") {
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.follow_vehicle_id =
      follow_vehicle_id.empty() ? std::to_string(lead_id) : follow_vehicle_id;
  input.planning_snapshot.ipts_function_mode = ipts_function_mode;
  input.planning_snapshot.is_in_same_lane = is_in_same_lane;
  input.planning_snapshot.find_valid_leading_vehicle = true;
  AddLead(&input, lead_id, center_x, length, lead_speed, lead_accel);

  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = ego_speed_mps;
  return frame;
}

const RiskEvidence* FirstPlatoonEvidence(const Frame& frame) {
  for (const auto& evidence :
       frame.safety_codriver_model().risk_ledger.evidences()) {
    if (evidence.source == RiskSource::PLATOON) {
      return &evidence;
    }
  }
  return nullptr;
}

bool Run(PlatoonSafetyTask* task, Frame* frame) {
  GuardianOutput output;
  return task->Execute(frame, &output);
}

void TestSkipsWhenNotInFollowContext() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame = MakeFollowFrame(10.0, 42, 16.0, 10.0, 10.0, 0.0, 1);
  ExpectTrue(Run(&task, &frame), "non-follow execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "lane-cruise should not write platoon evidence");
}

void TestSkipsWhenLeadMissing() {
  SafetyGuardianConfig config = MakeConfig();
  PlatoonSafetyTask task(MakeInjector(config));
  InputSnapshot input;
  input.planning_snapshot.has_message = true;
  input.planning_snapshot.follow_vehicle_id = "42";
  input.planning_snapshot.ipts_function_mode = 2;
  input.planning_snapshot.is_in_same_lane = true;
  input.lead_vehicles.received = true;
  input.lead_vehicles.last_receive_time_sec = 1.0;
  Frame frame;
  frame.Init(1, 1.0, input);
  auto* ego = frame.mutable_ego_model();
  ego->has_state = true;
  ego->state.valid = true;
  ego->state.speed_mps = 10.0;

  ExpectTrue(Run(&task, &frame), "missing lead execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "missing designated lead should not write evidence");
}

void TestSkipsWhenDisabled() {
  SafetyGuardianConfig config = MakeConfig();
  config.platoon_safety.enabled = false;
  PlatoonSafetyTask task(MakeInjector(config));
  Frame frame = MakeFollowFrame(10.0, 42, 14.0, 10.0, 10.0, 0.0);
  ExpectTrue(Run(&task, &frame), "disabled execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "disabled task should not write evidence");
}

void TestFarGapWritesNothing() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 31 - 6 - 5 = 20 m, THW=2.0 s, TTC unused (same speed).
  Frame frame = MakeFollowFrame(10.0, 42, 31.0, 10.0, 10.0, 0.0);
  ExpectTrue(Run(&task, &frame), "far gap execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "far same-speed lead should not write evidence");
}

void TestDistanceWarning() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 21 - 6 - 5 = 10 m → distance WARNING, THW=1.0 s.
  Frame frame = MakeFollowFrame(10.0, 42, 21.0, 10.0, 10.0, 0.0);
  ExpectTrue(Run(&task, &frame), "distance warning execute");
  const auto* evidence = FirstPlatoonEvidence(frame);
  ExpectTrue(evidence != nullptr, "distance warning should write evidence");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::WARNING,
               "gap=10 m should be WARNING");
    ExpectTrue(evidence->direction == RiskDirection::FRONT,
               "lead evidence should be FRONT");
    ExpectTrue(evidence->target_id == "42", "target id should match lead");
  }
}

void TestDistanceAndThwCritical() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 14 - 6 - 5 = 3 m → distance CRITICAL, THW=0.3 s CRITICAL.
  Frame frame = MakeFollowFrame(10.0, 42, 14.0, 10.0, 10.0, 0.0);
  ExpectTrue(Run(&task, &frame), "critical gap execute");
  const auto* evidence = FirstPlatoonEvidence(frame);
  ExpectTrue(evidence != nullptr, "critical gap should write evidence");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::CRITICAL,
               "gap=3 m should be CRITICAL");
  }
}

void TestTtcCriticalWithLargeGap() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 31 - 6 - 5 = 20 m, ego=20, lead=0 → TTC=1.0 s CRITICAL.
  Frame frame = MakeFollowFrame(20.0, 42, 31.0, 10.0, 0.0, 0.0);
  ExpectTrue(Run(&task, &frame), "ttc critical execute");
  const auto* evidence = FirstPlatoonEvidence(frame);
  ExpectTrue(evidence != nullptr, "closing TTC should write evidence");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::CRITICAL,
               "TTC=1.0 s should be CRITICAL");
  }
}

void TestOverlapIsCritical() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 10 - 6 - 5 = -1 m, center still ahead of rear axle.
  Frame frame = MakeFollowFrame(10.0, 42, 10.0, 10.0, 10.0, 0.0);
  ExpectTrue(Run(&task, &frame), "overlap execute");
  const auto* evidence = FirstPlatoonEvidence(frame);
  ExpectTrue(evidence != nullptr, "overlap should write evidence");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::CRITICAL,
               "body overlap gap should be CRITICAL");
  }
}

void TestLeadHardBrakeWithProximity() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 21 - 6 - 5 = 10 m (WARNING distance), same speed, lead a=-4.5.
  Frame frame = MakeFollowFrame(10.0, 42, 21.0, 10.0, 10.0, -4.5);
  ExpectTrue(Run(&task, &frame), "hard brake execute");
  const auto* evidence = FirstPlatoonEvidence(frame);
  ExpectTrue(evidence != nullptr, "near hard brake should write evidence");
  if (evidence != nullptr) {
    ExpectTrue(evidence->severity == RiskSeverity::CRITICAL,
               "near lead a=-4.5 should be CRITICAL");
  }
}

void TestFarHardBrakeDoesNotTrigger() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  // gap = 31 - 6 - 5 = 20 m, outside warning distance/THW.
  Frame frame = MakeFollowFrame(10.0, 42, 31.0, 10.0, 10.0, -4.5);
  ExpectTrue(Run(&task, &frame), "far hard brake execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "far lead hard brake should not write evidence");
}

void TestDifferentLaneSkipsPositiveGap() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame =
      MakeFollowFrame(10.0, 42, 14.0, 10.0, 10.0, 0.0, 2, false);
  ExpectTrue(Run(&task, &frame), "different lane execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "different-lane positive gap should not write evidence");
}

void TestMismatchedFollowIdDoesNotFallback() {
  PlatoonSafetyTask task(MakeInjector(MakeConfig()));
  Frame frame =
      MakeFollowFrame(10.0, 42, 14.0, 10.0, 10.0, 0.0, 2, true, "99");
  ExpectTrue(Run(&task, &frame), "mismatched id execute");
  ExpectTrue(FirstPlatoonEvidence(frame) == nullptr,
             "unmatched follow id should not pick another lead");
}

}  // namespace
}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSkipsWhenNotInFollowContext();
  deepway::safety_guardian::TestSkipsWhenLeadMissing();
  deepway::safety_guardian::TestSkipsWhenDisabled();
  deepway::safety_guardian::TestFarGapWritesNothing();
  deepway::safety_guardian::TestDistanceWarning();
  deepway::safety_guardian::TestDistanceAndThwCritical();
  deepway::safety_guardian::TestTtcCriticalWithLargeGap();
  deepway::safety_guardian::TestOverlapIsCritical();
  deepway::safety_guardian::TestLeadHardBrakeWithProximity();
  deepway::safety_guardian::TestFarHardBrakeDoesNotTrigger();
  deepway::safety_guardian::TestDifferentLaneSkipsPositiveGap();
  deepway::safety_guardian::TestMismatchedFollowIdDoesNotFallback();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " platoon safety task tests failed." << std::endl;
    return 1;
  }
  return 0;
}
