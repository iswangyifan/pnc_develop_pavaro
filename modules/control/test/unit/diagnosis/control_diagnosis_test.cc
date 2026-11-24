/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "diagnosis/control_diagnosis.h"

#include "common/local_view.h"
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

  // Build a minimal LocalView for diagnosis.
  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->mutable_path_point()->set_x(i * 10.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->set_v(speed);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  std::shared_ptr<DependencyInjector> injector_;
};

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

TEST_F(ControlDiagnosisTest, ProcNormalDrivingNoAlarm) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView(10.0);
  ControlCommand cmd;
  cmd.set_steering(0.0);
  cmd.set_wheel_torque(0.0);
  cmd.set_acceleration(0.0);
  cmd.mutable_debug()->mutable_lateral_debug()->set_real_steer_wheel_angle(0.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, ProcMultipleFramesStable) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  for (int i = 0; i < 10; ++i) {
    auto lv = MakeLocalView(10.0);
    ControlCommand cmd;
    cmd.set_steering(1.0 * i);
    cmd.set_wheel_torque(500.0);
    cmd.set_acceleration(0.5);
    cmd.mutable_debug()->mutable_lateral_debug()->set_real_steer_wheel_angle(1.0 * i);
    EXPECT_TRUE(diag.Proc(lv, cmd));
  }
}

TEST_F(ControlDiagnosisTest, ProcWithLargeLateralError) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);

  auto lv = MakeLocalView(15.0);
  ControlCommand cmd;
  cmd.set_steering(50.0);
  // Set large lateral error in debug to trigger alarm
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_x(100.0);
  cmd.mutable_debug()->mutable_mpc_sl_debug()
      ->mutable_matched_position_point()->mutable_path_point()->set_y(100.0);
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

TEST_F(ControlDiagnosisTest, ProcWithEstop) {
  ControlDiagnosis diag;
  AlarmReportConfig config;
  diag.Init(config, injector_);
  injector_->set_estop(true);

  auto lv = MakeLocalView(0.0);
  ControlCommand cmd;
  EXPECT_TRUE(diag.Proc(lv, cmd));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
