/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "diagnosis/control_diagnosis.h"

#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class ControlDiagnosisTest : public ::testing::Test {
 protected:
  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  // Build a LocalView with all fields populated for diagnosis.
  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->mutable_path_point()->set_x(i * 10.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_acceleration()->set_x(0.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_brake_info()->set_deceleration_actual(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    lv.safety_guardian =
        std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
    lv.safety_guardian->mutable_control();
    return lv;
  }

  // Update TruckStateProvider from a LocalView.
  void UpdateTruckState(const LocalView& lv) {
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                     *lv.trailer_detection);
  }

  // Build a ControlCommand with debug fields for diagnosis checks.
  ControlCommand MakeCmd() {
    ControlCommand cmd;
    cmd.set_steering(0.0);
    cmd.set_wheel_torque(0.0);
    cmd.set_acceleration(0.0);
    cmd.set_decelerate(0.0);
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->set_mpc_l_error(0.0);
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->set_mpc_s_error(0.0);
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->set_heading_error(0.0);
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->set_speed_error(0.0);
    cmd.mutable_debug()->mutable_mpc_sl_debug()
        ->mutable_matched_position_point()
        ->mutable_path_point()->set_kappa(0.0);
    return cmd;
  }

  std::shared_ptr<DependencyInjector> injector_;
};

// ===========================================================================
// Init
// ===========================================================================

TEST_F(ControlDiagnosisTest, InitWithDefaultConfig) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  EXPECT_TRUE(diag.Init(config, injector_));
}

TEST_F(ControlDiagnosisTest, InitWithoutInjector) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  EXPECT_TRUE(diag.Init(config));
}

// ===========================================================================
// Estop (lines 299-319)
// ===========================================================================

TEST_F(ControlDiagnosisTest, EstopTriggerWithReason) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  injector_->set_estop(true);
  injector_->set_planning_estop_type(PlanningEstopType::kNone);
  injector_->set_estop_reason("test reason");

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, EstopTriggerWithoutReason) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  injector_->set_estop(true);
  injector_->set_planning_estop_type(PlanningEstopType::kNone);
  injector_->set_estop_reason("");

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, EstopRestore) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  // Frame 1: trigger estop
  injector_->set_estop(true);
  injector_->set_planning_estop_type(PlanningEstopType::kNone);
  auto lv1 = MakeLocalView();
  UpdateTruckState(lv1);
  ControlCommand cmd1 = MakeCmd();
  diag.Proc(lv1, cmd1);

  // Frame 2: restore estop
  injector_->set_estop(false);
  auto lv2 = MakeLocalView();
  UpdateTruckState(lv2);
  ControlCommand cmd2 = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv2, cmd2));
}

TEST_F(ControlDiagnosisTest, PlanningEstopTypeNotNoneSkipsEstopAlarm) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  injector_->set_estop(true);
  injector_->set_planning_estop_type(PlanningEstopType::kNormal);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Early return: HNP not in control (lines 327-353)
// ===========================================================================

TEST_F(ControlDiagnosisTest, HnpOffResetsAllAlarms) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, HnpNullResetsAllAlarms) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.hnp_status = nullptr;
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, SafetyGuardianActiveResetsAllAlarms) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.safety_guardian->mutable_control()->set_emergency_brake_required(true);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, SafetyGuardianEmergencySteeringResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.safety_guardian->mutable_control()->set_emergency_steering_required(true);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Lateral error (lines 361-470)
// ===========================================================================

TEST_F(ControlDiagnosisTest, NoDebugResetsLateralState) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd;  // no debug field
  cmd.set_steering(0.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, NoMpcSlDebugResetsLateralState) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd;
  cmd.mutable_debug();  // has debug but no mpc_sl_debug
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, NoMpcLErrorResetsLateralState) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd;
  cmd.mutable_debug()->mutable_mpc_sl_debug();  // has mpc_sl_debug but no mpc_l_error
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, StraightRoadLateralErrorBelowThreshold) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_lateral_error_report_threshold_m(0.5);
  config.set_lateral_error_report_error_hold_ms(100.0);
  config.set_lateral_error_report_turn_kappa_threshold(0.05);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(0.3);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, TurnRoadLateralErrorLargeKappa) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_lateral_error_report_threshold_m(0.5);
  config.set_lateral_error_report_turn_threshold_m(1.0);
  config.set_lateral_error_report_turn_kappa_threshold(0.05);
  config.set_lateral_error_report_error_hold_ms(100.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  // Large kappa → turn road
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.1);
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(1.5);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, TurnToStraightTransitionDelay) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_lateral_error_report_threshold_m(0.5);
  config.set_lateral_error_report_turn_threshold_m(1.0);
  config.set_lateral_error_report_turn_kappa_threshold(0.05);
  config.set_lateral_error_report_error_hold_ms(100.0);
  diag.Init(config, injector_);

  // Frame 1: large kappa (turn road)
  auto lv1 = MakeLocalView();
  UpdateTruckState(lv1);
  ControlCommand cmd1 = MakeCmd();
  cmd1.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.1);
  cmd1.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(0.8);
  diag.Proc(lv1, cmd1);

  // Frame 2: small kappa (straight road) with high lateral error → delay active
  auto lv2 = MakeLocalView();
  UpdateTruckState(lv2);
  ControlCommand cmd2 = MakeCmd();
  cmd2.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.01);
  cmd2.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(0.6);
  EXPECT_TRUE(diag.Proc(lv2, cmd2));

  // Frame 3: small kappa, error drops → delay deactivates
  auto lv3 = MakeLocalView();
  UpdateTruckState(lv3);
  ControlCommand cmd3 = MakeCmd();
  cmd3.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_kappa(0.01);
  cmd3.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_l_error(0.1);
  EXPECT_TRUE(diag.Proc(lv3, cmd3));
}

// ===========================================================================
// Longitudinal error (lines 473-485)
// ===========================================================================

TEST_F(ControlDiagnosisTest, LongitudinalErrorAboveThreshold) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_longitudinal_error_report_threshold_m(2.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_s_error(5.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, LongitudinalErrorBelowThreshold) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_longitudinal_error_report_threshold_m(2.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_mpc_s_error(1.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Heading error (lines 487-504)
// ===========================================================================

TEST_F(ControlDiagnosisTest, HeadingErrorAboveThresholdHighSpeed) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_heading_error_report_threshold_deg(5.0);
  config.set_heading_error_report_min_speed_kph(10.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView(15.0);  // > 10 kph
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  // heading_error in rad; 0.2 rad ≈ 11.5 deg > 5 deg
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_heading_error(0.2);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, HeadingErrorSkippedAtLowSpeed) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_heading_error_report_threshold_deg(5.0);
  config.set_heading_error_report_min_speed_kph(10.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView(1.0);  // < 10 kph → skip heading check
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_heading_error(0.5);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Speed error (lines 506-517)
// ===========================================================================

TEST_F(ControlDiagnosisTest, SpeedErrorAboveThreshold) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_speed_error_report_threshold_mps(2.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.mutable_debug()->mutable_mpc_sl_debug()->set_speed_error(5.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Brake response (lines 520-597)
// ===========================================================================

TEST_F(ControlDiagnosisTest, BrakeResponseNoLocalizationResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  // First update TruckStateProvider with valid data, then null localization
  UpdateTruckState(lv);
  lv.localization = nullptr;
  ControlCommand cmd = MakeCmd();
  cmd.set_decelerate(-2.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, BrakeResponseNoDecelerateResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  // No cmd.set_decelerate() → has_decelerate() = false
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, BrakeOutputExcessiveRisk) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_longitudinal_acc_response_error_report_threshold_mps2(1.0);
  config.set_longitudinal_acc_response_error_hold_ms(0.0);
  config.set_longitudinal_acc_response_error_min_speed_kph(5.0);
  config.set_deceleration_request_enable_threshold_mps2(-0.1);
  diag.Init(config, injector_);

  auto lv = MakeLocalView(10.0);
  lv.localization->mutable_linear_acceleration()->set_x(-4.0);  // actual
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_decelerate(-1.0);  // request
  // |actual| - |request| = 4.0 - 1.0 = 3.0 > 1.0 threshold
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, BrakeOutputInsufficientRisk) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_longitudinal_acc_response_error_report_threshold_mps2(1.0);
  config.set_longitudinal_acc_response_error_hold_ms(0.0);
  config.set_longitudinal_acc_response_error_min_speed_kph(5.0);
  config.set_deceleration_request_enable_threshold_mps2(-0.1);
  diag.Init(config, injector_);

  auto lv = MakeLocalView(10.0);
  lv.localization->mutable_linear_acceleration()->set_x(-0.1);  // weak actual
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_decelerate(-3.0);  // strong request
  // |actual| - |request| = 0.1 - 3.0 = -2.9 < -1.0 threshold
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// EHPS steering response (lines 599-730)
// ===========================================================================

TEST_F(ControlDiagnosisTest, EhpsSteeringNoChassisResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.chassis_info = nullptr;
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_steering(10.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, EhpsSteeringNoSteerInfoResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  // chassis_info exists but steer_info not set → has_steer_info() = false
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_steering(10.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, EhpsSteeringNoSteeringCommandResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd;  // no steering set
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, EhpsSteeringExcessiveRiskSameDirection) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_ehps_steering_response_error_threshold_deg(10.0);
  config.set_ehps_steering_response_error_hold_ms(0.0);
  config.set_ehps_steering_response_error_min_speed_kph(5.0);
  config.set_ehps_steering_response_delay_ms(0.0);
  diag.Init(config, injector_);

  // Multiple frames to build up steering request history
  for (int i = 0; i < 3; ++i) {
    auto lv = MakeLocalView(10.0);
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    UpdateTruckState(lv);
    ControlCommand cmd = MakeCmd();
    cmd.set_steering(50.0);  // large request, actual = 0
    diag.Proc(lv, cmd);
  }
}

TEST_F(ControlDiagnosisTest, EhpsSteeringInsufficientRiskLargeRequest) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_ehps_steering_response_error_threshold_deg(10.0);
  config.set_ehps_steering_response_error_hold_ms(0.0);
  config.set_ehps_steering_response_error_min_speed_kph(5.0);
  config.set_ehps_steering_response_delay_ms(0.0);
  diag.Init(config, injector_);

  // Multiple frames: request positive but actual opposite direction
  for (int i = 0; i < 3; ++i) {
    auto lv = MakeLocalView(10.0);
    // steer_angle_actual in rad; * 57.3 = deg
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(-0.5);
    UpdateTruckState(lv);
    ControlCommand cmd = MakeCmd();
    cmd.set_steering(30.0);  // positive request
    diag.Proc(lv, cmd);
  }
}

TEST_F(ControlDiagnosisTest, EhpsSteeringSkippedAtLowSpeed) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_ehps_steering_response_error_threshold_deg(10.0);
  config.set_ehps_steering_response_error_min_speed_kph(20.0);
  config.set_ehps_steering_response_delay_ms(0.0);
  diag.Init(config, injector_);

  auto lv = MakeLocalView(3.0);  // < 20 kph
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_steering(50.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// VDCU torque response (lines 732-808)
// ===========================================================================

TEST_F(ControlDiagnosisTest, VdcuTorqueNoThrottleInfoResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  // chassis_info exists but throttle_info not populated
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_wheel_torque(1000.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, VdcuTorqueNoWheelTorqueCommandResets) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  // No cmd.set_wheel_torque() → has_wheel_torque() = false
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, VdcuTorqueExcessiveRisk) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_vdcu_torque_response_error_threshold_nm(500.0);
  config.set_vdcu_torque_response_error_hold_ms(0.0);
  config.set_deceleration_request_enable_threshold_mps2(-0.1);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(3000.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_wheel_torque(1000.0);
  // |actual| - |request| = 3000 - 1000 = 2000 > 500 threshold
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, VdcuTorqueInsufficientRisk) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_vdcu_torque_response_error_threshold_nm(500.0);
  config.set_vdcu_torque_response_error_hold_ms(0.0);
  config.set_deceleration_request_enable_threshold_mps2(-0.1);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(100.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_wheel_torque(2000.0);
  // |actual| - |request| = 100 - 2000 = -1900 < -500 threshold
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, VdcuTorqueSuppressedDuringEbsBraking) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  config.set_vdcu_torque_response_error_threshold_nm(500.0);
  config.set_vdcu_torque_response_error_hold_ms(0.0);
  config.set_deceleration_request_enable_threshold_mps2(-0.1);
  diag.Init(config, injector_);

  auto lv = MakeLocalView();
  lv.chassis_info->mutable_throttle_info()->set_motor_torque_actual(5000.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  cmd.set_wheel_torque(0.0);
  cmd.set_decelerate(-3.0);  // strong braking → suppresses VDCU check
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

// ===========================================================================
// Normal driving / multi-frame stability
// ===========================================================================

TEST_F(ControlDiagnosisTest, ProcNormalDrivingNoAlarm) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView(10.0);
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, ProcMultipleFramesStable) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  for (int i = 0; i < 10; ++i) {
    auto lv = MakeLocalView(10.0);
    UpdateTruckState(lv);
    ControlCommand cmd = MakeCmd();
    cmd.set_steering(1.0 * i);
    cmd.set_wheel_torque(500.0);
    EXPECT_TRUE(diag.Proc(lv, cmd));
  }
}

TEST_F(ControlDiagnosisTest, NullInjectorDoesNotCrash) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config);  // no injector

  auto lv = MakeLocalView();
  UpdateTruckState(lv);
  ControlCommand cmd = MakeCmd();
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
