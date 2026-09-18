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
#include "common/safety_codriver/min_alarm_hold.h"
#include "tasks/risk/dynamics/dynamics_monitor_task.h"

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
  config.dynamics_monitor.rollover_warning_enabled = false;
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

void FillChassisForSlip(Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->speed_mps = 10.0;
  chassis->front_left_wheel_speed_valid = true;
  chassis->front_right_wheel_speed_valid = true;
  chassis->front_left_wheel_speed_kph = 20.0;
  chassis->front_right_wheel_speed_kph = 20.0;
}

void FillEgoForRollover(Frame* frame) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  auto* ego = &ego_model->state;
  ego->valid = true;
  ego->lateral_acceleration_mps2 = 5.0;
}

void FillEgoAndChassisForDrifting(Frame* frame, double speed_mps = 20.0,
                                 double lat_accel_mps2 = 4.0,
                                 double yaw_rate = 1.0,
                                 double steer_angle_rad = 0.0,
                                 bool steer_rate_valid = false,
                                 double steer_rate_degps = 0.0) {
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
  chassis->steer_angle_speed_radps = steer_rate_degps;
}

}  // namespace

void TestSlipperyRoadRecordsModelIssue() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.slippery_road_enabled = true;
  config.dynamics_monitor.slip_rate_speed_threshold_kph = 5.0;
  config.dynamics_monitor.front_left_slip_rate_threshold = 0.15;
  config.dynamics_monitor.front_right_slip_rate_threshold = 0.15;
  config.dynamics_monitor.front_left_slip_count_threshold = 1;
  config.dynamics_monitor.front_right_slip_count_threshold = 1;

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

void FillEgoForRolloverWarning(Frame* frame, double lat_accel_mps2,
                               double yaw_rate, double speed_mps) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_state = true;
  auto* ego = &ego_model->state;
  ego->valid = true;
  ego->speed_mps = speed_mps;
  ego->yaw_rate = yaw_rate;
  ego->lateral_acceleration_mps2 = lat_accel_mps2;
}

bool RolloverWarningActive(const Frame& frame) {
  return frame.safety_codriver_model().alarms.ego_rollover_warn.active;
}

void TestRolloverRecordsModelIssue() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_rollover_enabled = true;
  config.dynamics_monitor.vehicle_ltr_threshold = 0.1;
  config.dynamics_monitor.vehicle_rollover_timer_sec = 0.1;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoForRollover(&frame0);
  ExpectTrue(task.Execute(&frame0, &output), "rollover frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first rollover frame should not alert");

  auto frame1 = MakeFrame(2, 0.1);
  FillEgoForRollover(&frame1);
  ExpectTrue(task.Execute(&frame1, &output), "rollover frame 1");
  ExpectDynamicsIssue(frame1, "VEHICLE_ROLLOVER");
}

SafetyGuardianConfig MakeDriftingTestConfig() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.vehicle_drifting_enabled = true;
  config.dynamics_monitor.drifting_speed_threshold_kph = 15.0;
  config.dynamics_monitor.drifting_lat_accel_gate_mps2 = 3.0;
  config.dynamics_monitor.drifting_max_steer_rate_degps = 200.0;
  config.dynamics_monitor.drifting_yaw_rate_threshold = 0.4;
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
    double steer_rate_degps) {
  auto frame0 = MakeFrame(1, 0.0);
  FillEgoAndChassisForDrifting(&frame0, speed_mps, lat_accel_mps2, yaw_rate,
                               steer_angle_rad, steer_rate_valid,
                               steer_rate_degps);
  ExpectTrue(task->Execute(&frame0, output), label + " frame 0");
  auto frame1 = MakeFrame(2, 0.1);
  FillEgoAndChassisForDrifting(&frame1, speed_mps, lat_accel_mps2, yaw_rate,
                               steer_angle_rad, steer_rate_valid,
                               steer_rate_degps);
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
  ExpectDriftingNotTriggeredAfterTwoFrames(
      &task, &output, "fast steer", 20.0, 4.0, 1.0, 0.0, true, 250.0);
}

void TestDriftingIgnoresUndersteer() {
  DynamicsMonitorTask task(MakeInjector(MakeDriftingTestConfig()));
  GuardianOutput output;
  // yaw_ref ≈ 1.0 rad/s with this steer; measured yaw is smaller → understeer.
  ExpectDriftingNotTriggeredAfterTwoFrames(
      &task, &output, "understeer", 20.0, 4.0, 0.2, 6051.575, false, 0.0);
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

void TestRolloverWarningLatchesAfterThreeFrames() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.rollover_warning_enabled = true;
  config.dynamics_monitor.rollover_warning_lat_accel_mps2 = 3.0;
  config.dynamics_monitor.rollover_warning_min_yaw_rate_radps = 0.05;
  config.dynamics_monitor.rollover_warning_min_speed_mps = 1.0;
  config.dynamics_monitor.rollover_warning_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;

  auto frame0 = MakeFrame(1, 0.0);
  FillEgoForRolloverWarning(&frame0, 3.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame0, &output), "rollover warning frame 0");
  ExpectTrue(!RolloverWarningActive(frame0),
             "rollover warning should wait for 3 frames");

  auto frame1 = MakeFrame(2, 0.1);
  FillEgoForRolloverWarning(&frame1, 3.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame1, &output), "rollover warning frame 1");
  ExpectTrue(!RolloverWarningActive(frame1),
             "rollover warning should still wait on frame 2");

  auto frame2 = MakeFrame(3, 0.2);
  FillEgoForRolloverWarning(&frame2, 3.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame2, &output), "rollover warning frame 2");
  ExpectTrue(RolloverWarningActive(frame2),
             "turning with ay>3 should latch rollover warning");
  ExpectTrue(frame2.ego_model().issues.empty(),
             "ay=3.5 warning should not raise LTR diagnostic issue");
  ExpectTrue(frame2.safety_codriver_model().risk_ledger.evidences().empty(),
             "rollover warning must not create risk evidence");

  auto cleared = MakeFrame(4, 0.3);
  FillEgoForRolloverWarning(&cleared, 0.0, 0.0, 10.0);
  ExpectTrue(task.Execute(&cleared, &output), "rollover warning cleared");
  ExpectTrue(!RolloverWarningActive(cleared),
             "rollover warning hold is applied in RiskAssessment, not here");
}

void TestRolloverWarningRequiresTurning() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.rollover_warning_enabled = true;
  config.dynamics_monitor.rollover_warning_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  FillEgoForRolloverWarning(&frame, 3.5, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ay 1");
  frame = MakeFrame(2, 0.1);
  FillEgoForRolloverWarning(&frame, 3.5, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ay 2");
  frame = MakeFrame(3, 0.2);
  FillEgoForRolloverWarning(&frame, 3.5, 0.0, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "straight high ay 3");
  ExpectTrue(!RolloverWarningActive(frame),
             "high ay without yaw should not warn");
}

void FillChassisForInsufficientBraking(Frame* frame, double ebs_mass_kg) {
  auto* ego_model = frame->mutable_ego_model();
  ego_model->has_chassis = true;
  auto* chassis = &ego_model->chassis;
  chassis->valid = true;
  chassis->ebs_vehicle_mass_kg = ebs_mass_kg;
}

InputSnapshot MakeControlInput(double control_mass_kg) {
  InputSnapshot input;
  input.control_snapshot.has_message = true;
  input.control_snapshot.vehicle_mass_kg = control_mass_kg;
  return input;
}

void TestInsufficientBrakingRecordsModelIssue() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.insufficient_braking_enabled = true;
  config.dynamics_monitor.vehicle_mass_estimated_skip_timer_sec = 0.0;
  config.dynamics_monitor.insufficient_braking_skip_timer_sec = 0.1;
  config.dynamics_monitor.vehicle_mass_diff_threshold_kg = 100.0;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  const auto input = MakeControlInput(40000.0);

  auto frame0 = MakeFrame(1, 0.0, input);
  FillChassisForInsufficientBraking(&frame0, 10000.0);
  ExpectTrue(task.Execute(&frame0, &output), "insufficient braking frame 0");
  ExpectTrue(frame0.safety_codriver_model().risk_ledger.evidences().empty(),
             "first insufficient braking frame should not alert");
  ExpectTrue(frame0.ego_model().issues.empty(),
             "first insufficient braking frame should not alert");

  auto frame1 = MakeFrame(2, 0.1, input);
  FillChassisForInsufficientBraking(&frame1, 10000.0);
  ExpectTrue(task.Execute(&frame1, &output), "insufficient braking frame 1");
  ExpectDynamicsIssue(frame1, "INSUFFICIENT_BRAKING_CAPACITY");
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
  config.dynamics_monitor.slip_rate_speed_threshold_kph = 5.0;
  config.dynamics_monitor.front_left_slip_rate_threshold = 0.15;
  config.dynamics_monitor.front_right_slip_rate_threshold = 0.15;
  config.dynamics_monitor.front_left_slip_count_threshold = 1;
  config.dynamics_monitor.front_right_slip_count_threshold = 1;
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

void TestRolloverWarningIgnoresLowLatAccel() {
  auto config = MakeDynamicsConfig();
  config.dynamics_monitor.rollover_warning_enabled = true;
  config.dynamics_monitor.rollover_warning_consecutive_frames = 3;

  DynamicsMonitorTask task(MakeInjector(config));
  GuardianOutput output;
  auto frame = MakeFrame(1, 0.0);
  FillEgoForRolloverWarning(&frame, 2.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "low ay 1");
  frame = MakeFrame(2, 0.1);
  FillEgoForRolloverWarning(&frame, 2.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "low ay 2");
  frame = MakeFrame(3, 0.2);
  FillEgoForRolloverWarning(&frame, 2.5, 0.2, 10.0);
  ExpectTrue(task.Execute(&frame, &output), "low ay 3");
  ExpectTrue(!RolloverWarningActive(frame),
             "turning with ay<=3 should not warn");
}

}  // namespace safety_guardian
}  // namespace deepway

int main() {
  deepway::safety_guardian::TestSlipperyRoadRecordsModelIssue();
  deepway::safety_guardian::TestRolloverRecordsModelIssue();
  deepway::safety_guardian::TestDriftingRecordsModelIssue();
  deepway::safety_guardian::TestDriftingIgnoresLowLatAccel();
  deepway::safety_guardian::TestDriftingIgnoresFastSteerRate();
  deepway::safety_guardian::TestDriftingIgnoresUndersteer();
  deepway::safety_guardian::TestDriftingRequiresSpeedEveryFrame();
  deepway::safety_guardian::TestInsufficientBrakingRecordsModelIssue();
  deepway::safety_guardian::TestDynamicsIssueHoldKeepsIssueForTwoSeconds();
  deepway::safety_guardian::TestMinAlarmHoldAndAlarmOutputHold();
  deepway::safety_guardian::TestRolloverWarningLatchesAfterThreeFrames();
  deepway::safety_guardian::TestRolloverWarningRequiresTurning();
  deepway::safety_guardian::TestRolloverWarningIgnoresLowLatAccel();

  if (deepway::safety_guardian::g_failures != 0) {
    std::cerr << deepway::safety_guardian::g_failures
              << " dynamics monitor tests failed." << std::endl;
    return 1;
  }
  std::cout << "dynamics monitor tests passed." << std::endl;
  return 0;
}
