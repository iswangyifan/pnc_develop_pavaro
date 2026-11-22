/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

#include "common/config/safety_guardian_config.h"
#include "common/foundation/dependency_injector.h"
#include "common/frame/frame.h"
#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"
#include "tasks/stages/risk_assessment_task.h"
#include "gtest/gtest.h"

namespace deepway {
namespace safety_guardian {

int g_failures = 0;

namespace {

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

SafetyGuardianConfig MakeDynamicsConfig() {
  SafetyGuardianConfig config;
  config.risk.min_alarm_hold_sec = 0.0;
  config.dynamics_monitor.enabled = true;
  config.dynamics_monitor.slippery_road_enabled = false;
  config.dynamics_monitor.vehicle_rollover_enabled = false;
  config.dynamics_monitor.vehicle_drifting_enabled = false;
  config.dynamics_monitor.insufficient_braking_enabled = false;
  config.dynamics_monitor.dynamics_nominal_period_sec = 0.1;
  config.dynamics_monitor.dynamics_max_delta_time_sec = 1.0;
  return config;
}

Frame MakeFrame(uint64_t sequence_num, double timestamp_sec,
                const InputSnapshot& input = InputSnapshot{}) {
  Frame frame;
  frame.Init(sequence_num, timestamp_sec, input);
  return frame;
}

RiskType DynamicsIssueRiskType(const std::string& code) {
  if (code == "SLIPPERY_ROAD") {
    return RiskType::EGO_SLIPPERY_ROAD;
  }
  if (code == "VEHICLE_ROLLOVER") {
    return RiskType::EGO_ROLLOVER;
  }
  if (code == "VEHICLE_DRIFTING") {
    return RiskType::EGO_DRIFTING;
  }
  if (code == "INSUFFICIENT_BRAKING_CAPACITY") {
    return RiskType::EGO_INSUFFICIENT_BRAKING;
  }
  return RiskType::UNKNOWN;
}

void ExpectDynamicsIssue(const Frame& frame, const std::string& code) {
  const auto& evidences = frame.safety_codriver_model().risk_ledger.evidences();
  ExpectTrue(!evidences.empty() &&
                 evidences.front().type == DynamicsIssueRiskType(code) &&
                 evidences.front().severity == RiskSeverity::WARNING,
             code + " should write WARNING ledger evidence");
  const auto& issues = frame.ego_model().issues;
  ExpectTrue(issues.size() == 1, code + " issue count");
  if (issues.empty()) {
    return;
  }
  ExpectTrue(issues.front().code == code, code + " code");
  ExpectTrue(!frame.safety_codriver_model().action_workspace.selected_trajectory().valid,
             code + " should not select a trajectory");
}

void FillChassisForSlip(Frame* frame, double speed_mps = 10.0,
                        double fl_kph = 20.0, double fr_kph = 20.0,
                        double rl_kph = -1.0, double rr_kph = -1.0,
                        bool wiper_valid = false, uint32_t wiper = 0) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->speed_mps = speed_mps;
  chassis->front_left_wheel_speed_valid = fl_kph >= 0.0;
  chassis->front_right_wheel_speed_valid = fr_kph >= 0.0;
  chassis->rear_left_wheel_speed_valid = rl_kph >= 0.0;
  chassis->rear_right_wheel_speed_valid = rr_kph >= 0.0;
  chassis->front_left_wheel_speed_kph = fl_kph >= 0.0 ? fl_kph : 0.0;
  chassis->front_right_wheel_speed_kph = fr_kph >= 0.0 ? fr_kph : 0.0;
  chassis->rear_left_wheel_speed_kph = rl_kph >= 0.0 ? rl_kph : 0.0;
  chassis->rear_right_wheel_speed_kph = rr_kph >= 0.0 ? rr_kph : 0.0;
  chassis->wiper_valid = wiper_valid;
  chassis->wiper = wiper;
}

void FillEgoForRollover(Frame* frame, double lat_accel_mps2 = 5.0,
                        double yaw_rate = 0.2, double speed_mps = 10.0) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  auto* ego = &ego_model->state;
  ego->valid = true;
  ego->lateral_acceleration_mps2 = lat_accel_mps2;
  ego->yaw_rate = yaw_rate;
  ego->speed_mps = speed_mps;
}

InputSnapshot MakeRolloverControlInput(double control_mass_kg) {
  InputSnapshot input;
  input.control_snapshot.has_message = true;
  input.control_snapshot.vehicle_mass_kg = control_mass_kg;
  return input;
}

SafetyGuardianConfig MakeRolloverProdConfig() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_ltr_threshold = 0.4;
  config.dynamics_monitor.rollover_center_of_mass_height_m = 1.878;
  config.dynamics_monitor.rollover_com_height_full_m = 2.08;
  config.dynamics_monitor.rollover_mass_empty_kg = 20000.0;
  config.dynamics_monitor.rollover_mass_full_kg = 48000.0;
  config.dynamics_monitor.rollover_track_width_m = 1.97;
  config.dynamics_monitor.gravity_mps2 = 9.8;
  config.dynamics_monitor.rollover_min_speed_mps = 1.0;
  config.dynamics_monitor.rollover_min_yaw_rate_radps = 0.05;
  config.dynamics_monitor.rollover_consecutive_frames = 2;
  return config;
}

void FillEgoAndChassisForDrifting(Frame* frame, double speed_mps = 20.0,
                                 double lat_accel_mps2 = 5.0,
                                 double yaw_rate = 1.0,
                                 double steer_angle_rad = 0.0,
                                 bool steer_rate_valid = false,
                                 double steer_rate_radps = 0.0) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  ego_model->has_chassis = true;
  auto* ego = &ego_model->state;
  ego->valid = true;
  ego->speed_mps = speed_mps;
  ego->lateral_acceleration_mps2 = lat_accel_mps2;
  ego->yaw_rate = yaw_rate;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->steer_angle_valid = true;
  chassis->steer_angle_rad = steer_angle_rad;
  chassis->steer_angle_speed_valid = steer_rate_valid;
  chassis->steer_angle_speed_radps = steer_rate_radps;
}

}  // namespace

void TestSlipperyRoadRecordsModelIssue() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_min_speed_mps = 1.0;
  config.dynamics_monitor.slip_rate_threshold = 0.10;
  config.dynamics_monitor.slip_count_threshold = 1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "slippery frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first slip frame should not alert");

  auto frame1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "slippery frame 1");
  ExpectDynamicsIssue(frame1, "SLIPPERY_ROAD");
}

void TestSlipperyRearDriveSpinTriggers() {
  // v=10 m/s=36 kph; rear wheel 50 kph → slip≈-0.39, |slip|>0.10.
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_threshold = 0.10;
  config.dynamics_monitor.slip_count_threshold = 1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto f0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&f0, 10.0, 36.0, 36.0, 50.0, 36.0);
  ExpectTrue(task.Execute(&f0, &output), "drive spin 0");
  auto f1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&f1, 10.0, 36.0, 36.0, 50.0, 36.0);
  ExpectTrue(task.Execute(&f1, &output), "drive spin 1");
  ExpectDynamicsIssue(f1, "SLIPPERY_ROAD");
}

void TestSlipperyFiniteSpeedWithoutValidFlagTriggers() {
  // Real bags often leave wheel_*_valid=false while speeds are populated.
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_count_threshold = 1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto f0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&f0, 10.0, 36.0, 36.0, 50.0, 36.0);
  auto* chassis0 = &f0.mutable_ego_model()->chassis;
  chassis0->front_left_wheel_speed_valid = false;
  chassis0->front_right_wheel_speed_valid = false;
  chassis0->rear_left_wheel_speed_valid = false;
  chassis0->rear_right_wheel_speed_valid = false;
  ExpectTrue(task.Execute(&f0, &output), "invalid-flag spin 0");
  ExpectTrue(f0.dynamics_monitor_debug().chassis.rear_left_wheel_speed_valid,
             "debug marks finite wheel speed usable");

  auto f1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&f1, 10.0, 36.0, 36.0, 50.0, 36.0);
  auto* chassis1 = &f1.mutable_ego_model()->chassis;
  chassis1->front_left_wheel_speed_valid = false;
  chassis1->front_right_wheel_speed_valid = false;
  chassis1->rear_left_wheel_speed_valid = false;
  chassis1->rear_right_wheel_speed_valid = false;
  ExpectTrue(task.Execute(&f1, &output), "invalid-flag spin 1");
  ExpectDynamicsIssue(f1, "SLIPPERY_ROAD");
}

void TestSlipperyWiperAloneDoesNotTrigger() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slippery_wiper_boost_hold_sec = 0.0;
  config.dynamics_monitor.slippery_wiper_status_code = 6;
  config.dynamics_monitor.slip_count_threshold = 1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // Matched wheels → |slip|≈0; wiper high-speed alone must not light.
  auto f0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&f0, 10.0, 36.0, 36.0, 36.0, 36.0, true, 6);
  ExpectTrue(task.Execute(&f0, &output), "wiper alone 0");
  auto f1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&f1, 10.0, 36.0, 36.0, 36.0, 36.0, true, 6);
  ExpectTrue(task.Execute(&f1, &output), "wiper alone 1");
  ExpectTrue(f1.ego_model().issues.empty(),
             "wiper alone must not raise SLIPPERY_ROAD");
}

void TestSlipperyWiperBoostLowersThreshold() {
  // |slip|≈0.083 with wheel 33 vs 36 kph: below 0.10, above boost 0.07.
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_threshold = 0.10;
  config.dynamics_monitor.slip_count_threshold = 1;
  config.dynamics_monitor.slippery_boost_slip_rate_threshold = 0.07;
  config.dynamics_monitor.slippery_boost_slip_count_threshold = 1;
  config.dynamics_monitor.slippery_wiper_boost_hold_sec = 0.05;
  config.dynamics_monitor.slippery_wiper_status_code = 6;
  config.dynamics_monitor.dynamics_nominal_period_sec = 0.1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto no_boost0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&no_boost0, 10.0, 33.0, 36.0, 36.0, 36.0, false, 0);
  ExpectTrue(task.Execute(&no_boost0, &output), "no boost 0");
  auto no_boost1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&no_boost1, 10.0, 33.0, 36.0, 36.0, 36.0, false, 0);
  ExpectTrue(task.Execute(&no_boost1, &output), "no boost 1");
  ExpectTrue(no_boost1.ego_model().issues.empty(),
             "without wiper boost 8.3% slip should stay under 10%");

  DynamicsMonitorTask boost_task(MakeInjector(config));
  auto b0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&b0, 10.0, 33.0, 36.0, 36.0, 36.0, true, 6);
  ExpectTrue(boost_task.Execute(&b0, &output), "boost arm 0");
  // First frame already accumulates 0.1s >= 0.05 hold → boost; count=1 not enough.
  ExpectTrue(b0.ego_model().issues.empty(), "boost first count should wait");
  auto b1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&b1, 10.0, 33.0, 36.0, 36.0, 36.0, true, 6);
  ExpectTrue(boost_task.Execute(&b1, &output), "boost frame 1");
  ExpectDynamicsIssue(b1, "SLIPPERY_ROAD");
}

bool RolloverHmiActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.ego_rollover_warn.active;
}

void TestRolloverRecordsModelIssue() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_ltr_threshold = 0.1;
  config.dynamics_monitor.rollover_min_speed_mps = 1.0;
  config.dynamics_monitor.rollover_min_yaw_rate_radps = 0.05;
  config.dynamics_monitor.rollover_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoForRollover(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "rollover frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first rollover frame should not alert");
  ExpectTrue(!RolloverHmiActive(frame0),
             "first rollover frame should not light HMI");

  auto frame1 = MakeFrame(2, 0.1);
  FillEgoForRollover(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "rollover frame 1");
  ExpectTrue(frame1.safety_codriver_model().risk_ledger.evidences().empty(),
             "second rollover frame should still wait");
  ExpectTrue(!RolloverHmiActive(frame1),
             "second rollover frame should not light HMI");

  auto frame2 = MakeFrame(3, 0.2);
  FillEgoForRollover(&frame2);
  ExpectTrue(task.Execute(&frame2, &output), "rollover frame 2");
  ExpectDynamicsIssue(frame2, "VEHICLE_ROLLOVER");
  ExpectTrue(RolloverHmiActive(frame2),
             "LTR hit after 3 frames should light ego_rollover_warn");
}

void TestRolloverRequiresTurning() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_ltr_threshold = 0.1;
  config.dynamics_monitor.rollover_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  FillEgoForRollover(&frame, 5.0, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ltr 1");
  frame = MakeFrame(2, 0.1);
  FillEgoForRollover(&frame, 5.0, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ltr 2");
  frame = MakeFrame(3, 0.2);
  FillEgoForRollover(&frame, 5.0, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ltr 3");
  ExpectTrue(!RolloverHmiActive(frame),
             "high LTR without yaw should not warn");
}

void TestRolloverRequiresSpeed() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_ltr_threshold = 0.1;
  config.dynamics_monitor.rollover_min_speed_mps = 1.0;
  config.dynamics_monitor.rollover_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  FillEgoForRollover(&frame, 5.0, 0.2, 0.5);
  ExpectTrue(task.Execute(&frame, &output), "low speed 1");
  frame = MakeFrame(2, 0.1);
  FillEgoForRollover(&frame, 5.0, 0.2, 0.5);
  ExpectTrue(task.Execute(&frame, &output), "low speed 2");
  frame = MakeFrame(3, 0.2);
  FillEgoForRollover(&frame, 5.0, 0.2, 0.5);
  ExpectTrue(task.Execute(&frame, &output), "low speed 3");
  ExpectTrue(!RolloverHmiActive(frame), "below min speed should not warn");
}

void TestRolloverFullMassMoreSensitiveThanEmpty() {
  // ay=2.0: empty h→LTR≈0.389 <0.4; full h→LTR≈0.431 >0.4.
  auto config = MakeRolloverProdConfig();
  GuardianOutput output;

  {
    DynamicsMonitorTask empty_task(
        MakeInjector(config));
    const auto empty_input = MakeRolloverControlInput(20000.0);
    auto f0 = MakeFrame(1, 0.0, empty_input);
    FillEgoForRollover(&f0, 2.0, 0.2, 10.0);
    ExpectTrue(empty_task.Execute(&f0, &output), "empty mass 0");
    auto f1 = MakeFrame(2, 0.1, empty_input);
    FillEgoForRollover(&f1, 2.0, 0.2, 10.0);
    ExpectTrue(empty_task.Execute(&f1, &output), "empty mass 1");
    ExpectTrue(!RolloverHmiActive(f1),
               "empty mass at ay=2.0 should stay below LTR 0.4");
  }

  {
    DynamicsMonitorTask full_task(MakeInjector(config));
    const auto full_input = MakeRolloverControlInput(48000.0);
    auto f0 = MakeFrame(1, 0.0, full_input);
    FillEgoForRollover(&f0, 2.0, 0.2, 10.0);
    ExpectTrue(full_task.Execute(&f0, &output), "full mass 0");
    ExpectTrue(!RolloverHmiActive(f0), "full mass needs 2 frames");
    auto f1 = MakeFrame(2, 0.1, full_input);
    FillEgoForRollover(&f1, 2.0, 0.2, 10.0);
    ExpectTrue(full_task.Execute(&f1, &output), "full mass 1");
    ExpectDynamicsIssue(f1, "VEHICLE_ROLLOVER");
  }
}

void TestRolloverLtrPointFourEmptyTriggers() {
  // Empty: ay=2.1 → LTR≈0.408 > 0.4.
  auto config = MakeRolloverProdConfig();
  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeRolloverControlInput(20000.0);

  auto f0 = MakeFrame(1, 0.0, input);
  FillEgoForRollover(&f0, 2.1, 0.2, 10.0);
  ExpectTrue(task.Execute(&f0, &output), "ltr04 frame 0");
  auto f1 = MakeFrame(2, 0.1, input);
  FillEgoForRollover(&f1, 2.1, 0.2, 10.0);
  ExpectTrue(task.Execute(&f1, &output), "ltr04 frame 1");
  ExpectDynamicsIssue(f1, "VEHICLE_ROLLOVER");
}

void TestRolloverNoMassFallsBackToEmptyHeight() {
  // No control/EBS mass → h=1.878; ay=2.0 → LTR≈0.389 < 0.4.
  auto config = MakeRolloverProdConfig();
  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto f0 = MakeFrame(1, 0.0);
  FillEgoForRollover(&f0, 2.0, 0.2, 10.0);
  ExpectTrue(task.Execute(&f0, &output), "no mass 0");
  auto f1 = MakeFrame(2, 0.1);
  FillEgoForRollover(&f1, 2.0, 0.2, 10.0);
  ExpectTrue(task.Execute(&f1, &output), "no mass 1");
  ExpectTrue(!RolloverHmiActive(f1),
             "fallback empty h at ay=2.0 should not warn");
}

SafetyGuardianConfig MakeDriftingTestConfig() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_drifting_enabled = true;
  config.dynamics_monitor.drifting_speed_threshold_kph = 15.0;
  config.dynamics_monitor.drifting_lat_accel_gate_mps2 = 4.0;
  config.dynamics_monitor.drifting_max_steer_rate_radps = 2.0;
  config.dynamics_monitor.drifting_steer_ratio = 24.85;
  config.dynamics_monitor.drifting_wheel_base_m = 5.0;
  config.dynamics_monitor.drifting_understeer_coefficient = 0.04;
  config.dynamics_monitor.drifting_yaw_rate_threshold = 0.6;
  // Short hold so two 0.1s frames can fire in unit tests.
  config.dynamics_monitor.drifting_timer_sec = 0.1;
  return config;
}

void TestDriftingRecordsModelIssue() {
  DynamicsMonitorTask task(MakeInjector(MakeDriftingTestConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoAndChassisForDrifting(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "drifting frame 0");
  ExpectTrue(frame0.ego_model().issues.empty(),
             "first drifting frame should not alert");

  auto frame1 = MakeFrame(2, 0.1);
  FillEgoAndChassisForDrifting(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "drifting frame 1");
  ExpectDynamicsIssue(frame1, "VEHICLE_DRIFTING");
}

void ExpectDriftingNotTriggeredAfterTwoFrames(
    DynamicsMonitorTask* task, GuardianOutput* output,
    const std::string& label, double speed_mps, double lat_accel_mps2,
    double yaw_rate, double steer_angle_rad, bool steer_rate_valid,
    double steer_rate_radps) {
  auto frame0 = MakeFrame(1, 0.0);
  FillEgoAndChassisForDrifting(&frame0, speed_mps, lat_accel_mps2, yaw_rate,
                               steer_angle_rad, steer_rate_valid,
                               steer_rate_radps);
  ExpectTrue(task->Execute(&frame0, output), label + " frame 0");
  auto frame1 = MakeFrame(2, 0.1);
  FillEgoAndChassisForDrifting(&frame1, speed_mps, lat_accel_mps2, yaw_rate,
                               steer_angle_rad, steer_rate_valid,
                               steer_rate_radps);
  ExpectTrue(task->Execute(&frame1, output), label + " frame 1");
  ExpectTrue(frame1.ego_model().issues.empty(),
             label + " should not raise VEHICLE_DRIFTING");
}

void TestDriftingIgnoresLowLatAccel() {
  DynamicsMonitorTask task(MakeInjector(MakeDriftingTestConfig()));
  GuardianOutput output;
  ExpectDriftingNotTriggeredAfterTwoFrames(
      &task, &output, "low ay", 20.0, 1.0, 1.0, 0.0, false, 0.0);
}

void TestDriftingIgnoresFastSteerRate() {
  DynamicsMonitorTask task(MakeInjector(MakeDriftingTestConfig()));
  GuardianOutput output;
  // max gate 2.0 rad/s; 2.5 should exclude the frame from the hold window.
  ExpectDriftingNotTriggeredAfterTwoFrames(
      &task, &output, "fast steer", 20.0, 5.0, 1.0, 0.0, true, 2.5);
}

void TestDriftingIgnoresUndersteer() {
  auto config = MakeDriftingTestConfig();
  // kv=0 → yaw_ref = v·δ/(L·ratio); steer=6.2125 → yaw_ref≈1.0 at v=20,L=5.
  config.dynamics_monitor.drifting_understeer_coefficient = 0.0;
  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  ExpectDriftingNotTriggeredAfterTwoFrames(
      &task, &output, "understeer", 20.0, 5.0, 0.2, 6.2125, false, 0.0);
}

void TestDriftingRequiresSpeedEveryFrame() {
  DynamicsMonitorTask task(MakeInjector(MakeDriftingTestConfig()));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoAndChassisForDrifting(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "speed drop frame 0");

  auto frame1 = MakeFrame(2, 0.1);
  FillEgoAndChassisForDrifting(&frame1, 2.0);
  ExpectTrue(task.Execute(&frame1, &output), "speed drop frame 1");
  ExpectTrue(frame1.ego_model().issues.empty(),
             "timer must reset when speed drops");

  auto frame2 = MakeFrame(3, 0.2);
  FillEgoAndChassisForDrifting(&frame2);
  ExpectTrue(task.Execute(&frame2, &output), "speed drop frame 2");
  ExpectTrue(frame2.ego_model().issues.empty(),
             "one recovered frame is not enough after reset");
}

void TestDriftingIgnoresShortHold() {
  auto config = MakeDriftingTestConfig();
  config.dynamics_monitor.drifting_timer_sec = 1.5;
  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoAndChassisForDrifting(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "short hold 0");
  auto frame1 = MakeFrame(2, 0.1);
  FillEgoAndChassisForDrifting(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "short hold 1");
  ExpectTrue(frame1.ego_model().issues.empty(),
             "high ay but hold < 1.5s must not alert");
}

void FillChassisForInsufficientBraking(Frame* frame, double ebs_mass_kg,
                                         double ax_mps2 = 0.0,
                                         bool ebs_fault = false) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->speed_mps = 5.0;
  chassis->acceleration_mps2 = ax_mps2;
  chassis->ebs_vehicle_mass_kg = ebs_mass_kg;
  chassis->ebs_fault = ebs_fault;
  // Tracking A uses localization longitudinal ax (EgoState), not chassis ax.
  ego_model->has_state = true;
  auto* ego = &ego_model->state;
  ego->valid = true;
  ego->speed_mps = 5.0;
  ego->acceleration_mps2 = ax_mps2;
}

InputSnapshot MakeControlInput(double control_mass_kg,
                               bool decelerate_valid = false,
                               double decelerate_mps2 = 0.0,
                               int hnp_work_status = 3) {
  InputSnapshot input;
  input.control_snapshot.has_message = true;
  input.control_snapshot.vehicle_mass_kg = control_mass_kg;
  input.control_snapshot.decelerate_isvalid = decelerate_valid;
  input.control_snapshot.decelerate = decelerate_mps2;
  // Insufficient braking evaluates only in HNP_CONTROL.
  input.chassis_snapshot.mutable_vehicle_body_info()->set_hnp_work_status(
      hnp_work_status);
  return input;
}

void ExpectInsufficientReasonContains(const Frame& frame,
                                      const std::string& tag) {
  const auto& evidences = frame.safety_codriver_model().risk_ledger.evidences();
  ExpectTrue(!evidences.empty(), "insufficient braking evidence missing");
  if (evidences.empty()) {
    return;
  }
  ExpectTrue(evidences.front().reason.find(tag) != std::string::npos,
             "insufficient braking reason should contain " + tag);
}

void TestInsufficientBrakingMassDiffExceeds() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.mass_diff_hold_sec = 0.1;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.1;
  config.dynamics_monitor.vehicle_mass_diff_ratio = 0.30;
  // Keep first-fire assertion free of interval side effects.
  config.dynamics_monitor.mass_diff_alarm_interval_sec = 0.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // control 30t − ebs 20t → ratio ≈ 0.333 > 0.30.
  const auto input = MakeControlInput(30000.0);

  auto frame0 = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame0, 20000.0);
  ExpectTrue(task.Execute(&frame0, &output), "mass diff frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first mass-diff frame should not alert");

  auto frame1 = MakeFrame(2, 0.1, input);
  FillChassisForInsufficientBraking(&frame1, 20000.0);
  ExpectTrue(task.Execute(&frame1, &output), "mass diff frame 1");
  ExpectDynamicsIssue(frame1, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame1, "mass_diff");
}

void TestInsufficientBrakingMassDiffAlarmInterval() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.mass_diff_hold_sec = 0.0;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.0;
  config.dynamics_monitor.vehicle_mass_diff_ratio = 0.30;
  config.dynamics_monitor.mass_diff_alarm_interval_sec = 0.3;
  config.dynamics_monitor.dynamics_nominal_period_sec = 0.1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeControlInput(30000.0);

  auto frame0 = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame0, 20000.0);
  ExpectTrue(task.Execute(&frame0, &output), "mass interval first");
  ExpectDynamicsIssue(frame0, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame0, "mass_diff");

  // Still over threshold, but inside re-alert interval → suppress.
  auto frame1 = MakeFrame(2, 0.1, input);
  FillChassisForInsufficientBraking(&frame1, 20000.0);
  ExpectTrue(task.Execute(&frame1, &output), "mass interval suppress 1");
  ExpectTrue(frame1.ego_model().issues.empty(),
             "mass_diff should stay quiet inside alarm interval");

  auto frame2 = MakeFrame(3, 0.2, input);
  FillChassisForInsufficientBraking(&frame2, 20000.0);
  ExpectTrue(task.Execute(&frame2, &output), "mass interval suppress 2");
  ExpectTrue(frame2.ego_model().issues.empty(),
             "mass_diff should stay quiet before interval elapses");

  // After ~0.3s cooldown ticks, C may report again.
  auto frame3 = MakeFrame(4, 0.3, input);
  FillChassisForInsufficientBraking(&frame3, 20000.0);
  ExpectTrue(task.Execute(&frame3, &output), "mass interval rearm");
  ExpectDynamicsIssue(frame3, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame3, "mass_diff");
}

void TestInsufficientBrakingMassDiffBelowThreshold() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.mass_diff_hold_sec = 0.0;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.0;
  config.dynamics_monitor.vehicle_mass_diff_ratio = 0.30;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // 5t / 25t = 0.20 stays under 0.30 ratio.
  const auto input = MakeControlInput(25000.0);

  auto frame = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame, 20000.0);
  ExpectTrue(task.Execute(&frame, &output), "mass diff below");
  ExpectTrue(frame.ego_model().issues.empty(),
             "mass diff below ratio must not alert");
}

void TestInsufficientBrakingMassDiffReverseDoesNotAlert() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.mass_diff_hold_sec = 0.0;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.0;
  config.dynamics_monitor.vehicle_mass_diff_ratio = 0.30;
  config.dynamics_monitor.mass_diff_alarm_interval_sec = 0.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // ebs heavier by 10t (control 20t, ebs 30t) → reverse gap, must not alert.
  const auto input = MakeControlInput(20000.0);
  auto frame = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame, 30000.0);
  ExpectTrue(task.Execute(&frame, &output), "mass diff reverse");
  ExpectTrue(frame.ego_model().issues.empty(),
             "ebs heavier than control must not alert mass_diff");
}

void TestInsufficientBrakingMassDiffSkipsZeroMass() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.mass_diff_hold_sec = 0.0;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.0;
  config.dynamics_monitor.vehicle_mass_diff_ratio = 0.30;
  config.dynamics_monitor.mass_diff_alarm_interval_sec = 0.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  // control mass == 0 → skip C (must not clamp into [min,max] and fire).
  auto frame_ctrl = MakeFrame(1, 0.0, MakeControlInput(0.0));
  FillChassisForInsufficientBraking(&frame_ctrl, 20000.0);
  ExpectTrue(task.Execute(&frame_ctrl, &output), "zero control mass");
  ExpectTrue(frame_ctrl.ego_model().issues.empty(),
             "zero control mass must skip mass_diff");
  ExpectTrue(frame_ctrl.dynamics_monitor_debug().braking.info.find(
                 "zero_control_mass") != std::string::npos,
             "info should mark zero_control_mass");

  // ebs mass == 0 → skip C.
  auto frame_ebs = MakeFrame(2, 0.1, MakeControlInput(30000.0));
  FillChassisForInsufficientBraking(&frame_ebs, 0.0);
  ExpectTrue(task.Execute(&frame_ebs, &output), "zero ebs mass");
  ExpectTrue(frame_ebs.ego_model().issues.empty(),
             "zero ebs mass must skip mass_diff");
  ExpectTrue(frame_ebs.dynamics_monitor_debug().braking.info.find(
                 "zero_ebs_mass") != std::string::npos,
             "info should mark zero_ebs_mass");
}

void TestInsufficientBrakingTracking() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 600.0;
  config.dynamics_monitor.braking_tracking_intent_mps2 = -0.8;
  config.dynamics_monitor.braking_tracking_margin_mps2 = 0.5;
  config.dynamics_monitor.braking_tracking_hold_sec = 0.1;
  // Keep legacy timing: no onset grace in this case.
  config.dynamics_monitor.braking_tracking_grace_sec = 0.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // a_cmd=-2.0, a_meas=-1.0 → meas > cmd+margin (-1 > -1.5).
  const auto input = MakeControlInput(20000.0, true, -2.0);

  auto frame0 = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame0, 20000.0, -1.0);
  ExpectTrue(task.Execute(&frame0, &output), "tracking frame 0");
  ExpectTrue(frame0.ego_model().issues.empty(),
             "first tracking frame should not alert");

  auto frame1 = MakeFrame(2, 0.1, input);
  FillChassisForInsufficientBraking(&frame1, 20000.0, -1.0);
  ExpectTrue(task.Execute(&frame1, &output), "tracking frame 1");
  ExpectDynamicsIssue(frame1, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame1, "tracking");
}

void TestInsufficientBrakingTrackingGraceSuppresses() {
  // grace=0.3 / period=0.1 → frames 0..2 stay in grace; error present but
  // tracking_risk_count forced to 0.
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 600.0;
  config.dynamics_monitor.braking_tracking_intent_mps2 = -0.8;
  config.dynamics_monitor.braking_tracking_margin_mps2 = 0.5;
  config.dynamics_monitor.braking_tracking_hold_sec = 0.1;
  config.dynamics_monitor.braking_tracking_grace_sec = 0.3;
  config.dynamics_monitor.dynamics_nominal_period_sec = 0.1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeControlInput(20000.0, true, -2.0);

  for (int i = 0; i < 3; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), i * 0.1, input);
    FillChassisForInsufficientBraking(&frame, 20000.0, -1.0);
    ExpectTrue(task.Execute(&frame, &output),
               "tracking grace suppress frame " + std::to_string(i));
    ExpectTrue(frame.ego_model().issues.empty(),
               "within tracking grace must not alert");
    ExpectTrue(frame.dynamics_monitor_debug().braking.info.find("in_grace=Y") !=
                   std::string::npos,
               "info should mark in_grace=Y during grace");
  }
}

void TestInsufficientBrakingTrackingGraceThenAlerts() {
  // After grace elapses, same a_cmd vs a_meas error must accumulate hold.
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 600.0;
  config.dynamics_monitor.braking_tracking_intent_mps2 = -0.8;
  config.dynamics_monitor.braking_tracking_margin_mps2 = 0.5;
  config.dynamics_monitor.braking_tracking_hold_sec = 0.1;
  config.dynamics_monitor.braking_tracking_grace_sec = 0.3;
  config.dynamics_monitor.dynamics_nominal_period_sec = 0.1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeControlInput(20000.0, true, -2.0);

  // Frames 0..2: grace (elapsed 0 / 0.1 / 0.2).
  for (int i = 0; i < 3; ++i) {
    auto frame = MakeFrame(static_cast<uint64_t>(i + 1), i * 0.1, input);
    FillChassisForInsufficientBraking(&frame, 20000.0, -1.0);
    ExpectTrue(task.Execute(&frame, &output),
               "tracking grace wait frame " + std::to_string(i));
    ExpectTrue(frame.ego_model().issues.empty(),
               "grace frames must not alert");
  }

  // Frame 3: elapsed=0.3 → out of grace, risk_count=1, hold=0.1 not yet > 0.1.
  auto frame3 = MakeFrame(4, 0.3, input);
  FillChassisForInsufficientBraking(&frame3, 20000.0, -1.0);
  ExpectTrue(task.Execute(&frame3, &output), "tracking post-grace frame 3");
  ExpectTrue(frame3.ego_model().issues.empty(),
             "first post-grace risk frame should not alert yet");
  ExpectTrue(frame3.dynamics_monitor_debug().braking.info.find("in_grace=N") !=
                 std::string::npos,
             "info should mark in_grace=N after grace");

  // Frame 4: risk_count=2, hold=0.2 > 0.1 → alert.
  auto frame4 = MakeFrame(5, 0.4, input);
  FillChassisForInsufficientBraking(&frame4, 20000.0, -1.0);
  ExpectTrue(task.Execute(&frame4, &output), "tracking post-grace frame 4");
  ExpectDynamicsIssue(frame4, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame4, "tracking");
}

void TestInsufficientBrakingEbsFault() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 600.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeControlInput(20000.0);

  auto frame = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame, 20000.0, 0.0, true);
  ExpectTrue(task.Execute(&frame, &output), "ebs fault");
  ExpectDynamicsIssue(frame, "INSUFFICIENT_BRAKING_CAPACITY");
  ExpectInsufficientReasonContains(frame, "ebs_fault");
}

void TestInsufficientBrakingRequiresHnpControl() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 600.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  // Same ebs_fault stimulus, but HNP_READY (2) — must not evaluate.
  const auto input = MakeControlInput(20000.0, false, 0.0, 2);

  auto frame = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame, 20000.0, 0.0, true);
  ExpectTrue(task.Execute(&frame, &output), "non-hnp ebs fault");
  ExpectTrue(frame.safety_codriver_model().risk_ledger.evidences().empty(),
             "insufficient braking must require IsHnpControl");
  ExpectTrue(frame.dynamics_monitor_debug().braking.info.find(
                 "skip=non_hnp_control") != std::string::npos,
             "info should mark skip=non_hnp_control");
}

void TestInsufficientBrakingRecordsModelIssue() {
  TestInsufficientBrakingMassDiffExceeds();
}

void FillChassisClearSlip(Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->speed_mps = 0.0;
}

void TestDynamicsIssueHoldKeepsIssueForTwoSeconds() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_min_speed_mps = 1.0;
  config.dynamics_monitor.slip_rate_threshold = 0.15;
  config.dynamics_monitor.slip_count_threshold = 1;
  config.risk.min_alarm_hold_sec = 1.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "hold warmup");
  ExpectTrue(frame0.ego_model().issues.empty(), "hold warmup should not alert");

  auto frame1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "hold trigger");
  ExpectDynamicsIssue(frame1, "SLIPPERY_ROAD");

  auto held = MakeFrame(3, 1.0);
  FillChassisClearSlip(&held);
  ExpectTrue(task.Execute(&held, &output), "hold active");
  ExpectDynamicsIssue(held, "SLIPPERY_ROAD");

  auto expired = MakeFrame(4, 2.1);
  FillChassisClearSlip(&expired);
  ExpectTrue(task.Execute(&expired, &output), "hold expired");
  ExpectTrue(expired.ego_model().issues.empty(),
             "dynamics issue should drop after min_alarm_hold_sec");
}

void TestMinAlarmHoldAndAlarmOutputHold() {
  MinAlarmHold hold;
  ExpectTrue(hold.Apply(true, 0.0, 2.0), "raw true stays true");
  ExpectTrue(hold.Apply(false, 1.0, 2.0), "hold keeps alarm inside window");
  ExpectTrue(!hold.Apply(false, 2.0, 2.0), "hold expires at hold_sec");

  MinAlarmHold no_hold;
  ExpectTrue(no_hold.Apply(true, 0.0, 0.0), "zero hold still reports raw true");
  ExpectTrue(!no_hold.Apply(false, 0.1, 0.0), "zero hold drops immediately");

  AlarmOutputHold alarms_hold;
  AlarmOutput alarms;
  alarms.ego_rollover_warn.active = true;
  alarms_hold.Apply(&alarms, 0.0, 2.0);
  ExpectTrue(alarms.ego_rollover_warn.active, "alarm hold records raw");

  alarms.Clear();
  alarms_hold.Apply(&alarms, 1.0, 2.0);
  ExpectTrue(alarms.ego_rollover_warn.active,
             "rollover stays held after raw drop");
  ExpectTrue(!alarms.front_veh_collision_warn.active,
             "other channels stay off");

  alarms.Clear();
  alarms_hold.Apply(&alarms, 2.0, 2.0);
  ExpectTrue(!alarms.ego_rollover_warn.active, "rollover expires at hold_sec");
}

void TestBrakePrefillFollowsHeldAlarms() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_min_speed_mps = 1.0;
  config.dynamics_monitor.slip_rate_threshold = 0.15;
  config.dynamics_monitor.slip_count_threshold = 1;
  config.risk.min_alarm_hold_sec = 1.0;

  RiskAssessmentTask task(MakeInjector(config));
  ExpectTrue(task.Init(), "brake prefill risk stage init");
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillChassisForSlip(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "prefill warmup");
  ExpectTrue(!output.brake_prefill_required,
             "warmup slippery should not request prefill");

  auto frame1 = MakeFrame(2, 0.1);
  FillChassisForSlip(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "prefill trigger");
  ExpectTrue(frame1.safety_codriver_model().alarms.road_slippery_warn.active,
             "trigger lights slippery alarm");
  ExpectTrue(output.brake_prefill_required,
             "active alarm requests brake prefill");

  auto held = MakeFrame(3, 1.0);
  FillChassisClearSlip(&held);
  ExpectTrue(task.Execute(&held, &output), "prefill hold");
  ExpectTrue(held.safety_codriver_model().alarms.road_slippery_warn.active,
             "min_alarm_hold keeps slippery light");
  ExpectTrue(output.brake_prefill_required,
             "held alarm keeps brake_prefill_required");

  auto expired = MakeFrame(4, 1.2);
  FillChassisClearSlip(&expired);
  ExpectTrue(task.Execute(&expired, &output), "prefill expired");
  ExpectTrue(!expired.safety_codriver_model().alarms.road_slippery_warn.active,
             "slippery light drops after hold");
  ExpectTrue(!output.brake_prefill_required,
             "brake_prefill_required clears with held alarms");
}

void TestDynamicsMonitorDebugPopulatesWhenNotTriggered() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_drifting_enabled = true;
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.slip_rate_min_speed_mps = 1.0;
  config.dynamics_monitor.slip_rate_threshold = 0.10;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  // Matched wheels → no slippery; mild ay → no rollover/drifting.
  FillChassisForSlip(&frame, 10.0, 36.0, 36.0, 36.0, 36.0);
  FillEgoForRollover(&frame, 0.5, 0.02, 10.0);
  frame.mutable_ego_model()->chassis.steer_angle_valid = true;
  frame.mutable_ego_model()->chassis.steer_angle_rad = 0.1;

  ExpectTrue(task.Execute(&frame, &output), "debug populate execute");
  const auto& dbg = frame.dynamics_monitor_debug();
  ExpectTrue(dbg.enabled, "debug.enabled");
  ExpectTrue(dbg.chassis.valid, "debug.chassis.valid");
  ExpectTrue(std::fabs(dbg.chassis.front_left_wheel_speed_kph - 36.0) < 1.0e-6,
             "debug chassis wheel speed");
  ExpectTrue(dbg.ego.valid, "debug.ego.valid");
  ExpectTrue(std::fabs(dbg.ego.ay_mps2 - 0.5) < 1.0e-6, "debug ego ay");
  ExpectTrue(!dbg.slippery.triggered, "slippery not triggered");
  ExpectTrue(!dbg.rollover.triggered, "rollover not triggered");
  ExpectTrue(!dbg.drifting.triggered, "drifting not triggered");
  ExpectTrue(std::fabs(dbg.slippery_extras.fl_slip) < 1.0e-6,
             "matched wheels zero slip");
  ExpectTrue(std::fabs(dbg.rollover_extras.ltr) > 0.0, "ltr computed");
  ExpectTrue(!dbg.rollover_extras.yaw_ok, "yaw gate fails at 0.02");
  ExpectTrue(!dbg.drifting_extras.ay_ok, "ay gate fails at 0.5");
  ExpectTrue(!dbg.slippery.info.empty(), "slippery info filled");
  ExpectTrue(!dbg.rollover.info.empty(), "rollover info filled");
  ExpectTrue(!dbg.drifting.info.empty(), "drifting info filled");
  ExpectTrue(!dbg.braking.info.empty(), "braking info filled");
}

}  // namespace safety_guardian
}  // namespace deepway

TEST(dynamics_monitor_task_unit_test, TestSlipperyRoadRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSlipperyRoadRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestSlipperyRearDriveSpinTriggers) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSlipperyRearDriveSpinTriggers();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestSlipperyFiniteSpeedWithoutValidFlagTriggers) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSlipperyFiniteSpeedWithoutValidFlagTriggers();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestSlipperyWiperAloneDoesNotTrigger) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSlipperyWiperAloneDoesNotTrigger();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestSlipperyWiperBoostLowersThreshold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestSlipperyWiperBoostLowersThreshold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverRequiresTurning) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverRequiresTurning();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverRequiresSpeed) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverRequiresSpeed();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverFullMassMoreSensitiveThanEmpty) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverFullMassMoreSensitiveThanEmpty();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverLtrPointFourEmptyTriggers) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverLtrPointFourEmptyTriggers();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestRolloverNoMassFallsBackToEmptyHeight) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestRolloverNoMassFallsBackToEmptyHeight();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingIgnoresLowLatAccel) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingIgnoresLowLatAccel();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingIgnoresFastSteerRate) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingIgnoresFastSteerRate();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingIgnoresUndersteer) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingIgnoresUndersteer();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingRequiresSpeedEveryFrame) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingRequiresSpeedEveryFrame();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDriftingIgnoresShortHold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDriftingIgnoresShortHold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingRecordsModelIssue) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingRecordsModelIssue();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingMassDiffBelowThreshold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingMassDiffBelowThreshold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingMassDiffReverseDoesNotAlert) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingMassDiffReverseDoesNotAlert();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingMassDiffSkipsZeroMass) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingMassDiffSkipsZeroMass();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingMassDiffAlarmInterval) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingMassDiffAlarmInterval();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingTracking) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingTracking();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingTrackingGraceSuppresses) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingTrackingGraceSuppresses();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingTrackingGraceThenAlerts) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingTrackingGraceThenAlerts();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingEbsFault) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingEbsFault();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestInsufficientBrakingRequiresHnpControl) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestInsufficientBrakingRequiresHnpControl();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDynamicsIssueHoldKeepsIssueForTwoSeconds) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDynamicsIssueHoldKeepsIssueForTwoSeconds();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestMinAlarmHoldAndAlarmOutputHold) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestMinAlarmHoldAndAlarmOutputHold();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestBrakePrefillFollowsHeldAlarms) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestBrakePrefillFollowsHeldAlarms();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

TEST(dynamics_monitor_task_unit_test, TestDynamicsMonitorDebugPopulatesWhenNotTriggered) {
  deepway::safety_guardian::g_failures = 0;
  deepway::safety_guardian::TestDynamicsMonitorDebugPopulatesWhenNotTriggered();
  EXPECT_EQ(deepway::safety_guardian::g_failures, 0) << "legacy assertion failure";
}

