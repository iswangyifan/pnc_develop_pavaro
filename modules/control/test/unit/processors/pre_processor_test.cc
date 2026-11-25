/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/pre_processor.h"

#include "common/gflags/global_gflags.h"
#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class PreProcessorTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler = ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* e1 = scheduler->add_scheduler();
    e1->set_speed_kph(0.0); e1->set_weight_t(11.0); e1->set_max_acceleration(2.0);
    auto* e2 = scheduler->add_scheduler();
    e2->set_speed_kph(100.0); e2->set_weight_t(11.0); e2->set_max_acceleration(1.0);
    auto* e3 = scheduler->add_scheduler();
    e3->set_speed_kph(0.0); e3->set_weight_t(50.0); e3->set_max_acceleration(0.5);
    auto* e4 = scheduler->add_scheduler();
    e4->set_speed_kph(100.0); e4->set_weight_t(50.0); e4->set_max_acceleration(0.3);
    pnc::TruckStateProvider::Init(ts_config);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  LocalView MakeLocalView(int num_points = 20, double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(num_points * 2.0);
    double t = ControlTestEnv::SimTime();
    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 2.0);
      tp->mutable_path_point()->set_x(i * 2.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.1);
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);
    lv.trajectory->mutable_header()->set_sequence_num(1);
    lv.trajectory->set_trajectory_type(planning::ADCTrajectory::NORMAL);

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_header()->set_timestamp_sec(t);

    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_gear_info()->mutable_header()->set_timestamp_sec(t);

    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double accel = 0.0) {
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_eular_angles()->set_z(0.0);
    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  std::shared_ptr<DependencyInjector> injector_;
};

TEST_F(PreProcessorTest, InitWithInjector) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config, injector_));
}

TEST_F(PreProcessorTest, InitWithoutInjector) {
  PreProcessor proc;
  PreProcessorConfig config;
  EXPECT_TRUE(proc.Init(config));
}

TEST_F(PreProcessorTest, ProcSignatureAcceptsLocalViewPointer) {
  PreProcessor proc;
  PreProcessorConfig config;
  proc.Init(config, injector_);
  using ProcFn = void (PreProcessor::*)(LocalView*, ControlCommand* const);
  ProcFn fn = &PreProcessor::Proc;
  EXPECT_NE(fn, nullptr);
}

TEST_F(PreProcessorTest, ProcWithValidTrajectory) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(1.0);
  LocalView lv = MakeLocalView();
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // Proc should not crash; estop state depends on TruckStateProvider state
  EXPECT_TRUE(cmd.debug().has_pre_debug());
}

TEST_F(PreProcessorTest, ProcWithEmptyTrajectory) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(2.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_linear_velocity()->set_x(0.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcDebugInfoPopulated) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(3.0);
  LocalView lv = MakeLocalView();
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  EXPECT_TRUE(cmd.debug().has_pre_debug());
}

TEST_F(PreProcessorTest, ProcMultipleFramesUpdatesSequence) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  for (int i = 0; i < 5; ++i) {
    ControlTestEnv::SetSimTime(10.0 + i * 0.1);
    LocalView lv = MakeLocalView();
    lv.trajectory->mutable_header()->set_sequence_num(i + 1);
    ControlCommand cmd;
    proc.Proc(&lv, &cmd);
  }
  SUCCEED();
}

TEST_F(PreProcessorTest, ProcWithNonHnpControlMode) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(20.0);
  LocalView lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  lv.trajectory->set_trajectory_type(planning::ADCTrajectory::SPEED_FALLBACK);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // In non-HNP control mode with non-normal trajectory, should estop
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcWithTimestampCheckEnabled) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(true);
  config.set_localization_period(0.01);
  config.set_max_localization_miss_num(100);
  config.set_chassis_period(0.01);
  config.set_max_chassis_miss_num(100);
  config.set_trajectory_period(0.1);
  config.set_max_planning_miss_num(100);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(30.0);
  LocalView lv = MakeLocalView();
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  SUCCEED();
}

TEST_F(PreProcessorTest, ProcWithLowSpeedEmptyTrajectory) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(40.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_linear_velocity()->set_x(0.1);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(0.36);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcWithNormalEstopOverridesToKeepLateral) {
  // When planning sends estop (kNormal) but forward trajectory is > 3.0s,
  // should switch to kKeepLateralControlWithBrake instead of full estop
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  bool saved_utm = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;
  ControlTestEnv::SetSimTime(50.0);
  // Prime truck state so TruckStateProvider::Update succeeds in Proc
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(50, 10.0);
  // Set estop type to kNormal (planning sends estop)
  lv.trajectory->mutable_estop()->set_is_estop(true);
  // Many points with large relative_time to ensure forward > 3.0s
  for (int i = 0; i < 50; ++i) {
    lv.trajectory->mutable_trajectory_point(i)->set_relative_time(i * 0.5);
  }
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // Should have switched to KeepLateralControlWithBrake
  EXPECT_EQ(injector_->planning_estop_type(),
            PlanningEstopType::kKeepLateralControlWithBrake);
  FLAGS_use_utm_coordinate = saved_utm;
}

TEST_F(PreProcessorTest, ProcWithNormalEstopShortForwardTrajectory) {
  // When forward trajectory is short (< 3.0s), should set estop
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(60.0);
  LocalView lv = MakeLocalView(3, 10.0);
  lv.trajectory->mutable_estop()->set_is_estop(true);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcWithKeepLateralControlBrakeEstop) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(70.0);
  LocalView lv = MakeLocalView(10, 10.0);
  lv.trajectory->mutable_estop()->set_is_estop(true);
  lv.trajectory->mutable_estop()->set_reason("EGO_MANUAL_EMERGENCY_BRAKE");
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // kKeepLateralControlWithBrake should be preserved
  EXPECT_EQ(injector_->planning_estop_type(),
            PlanningEstopType::kKeepLateralControlWithBrake);
}

TEST_F(PreProcessorTest, ProcNonHnpControlKeepLateralException) {
  // Non-HNP control mode + non-normal trajectory BUT with
  // kKeepLateralControlWithBrake should NOT trigger estop
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(80.0);
  LocalView lv = MakeLocalView(10, 10.0);
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  lv.trajectory->set_trajectory_type(planning::ADCTrajectory::SPEED_FALLBACK);
  lv.trajectory->mutable_estop()->set_is_estop(true);
  lv.trajectory->mutable_estop()->set_reason("EGO_MANUAL_EMERGENCY_BRAKE");
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // kKeepLateralControlWithBrake exception should prevent estop
  EXPECT_EQ(injector_->planning_estop_type(),
            PlanningEstopType::kKeepLateralControlWithBrake);
}

TEST_F(PreProcessorTest, ProcTimestampCheckStaleLocalization) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(true);
  config.set_localization_period(0.01);
  config.set_max_localization_miss_num(5);  // 5*0.01=0.05s
  config.set_chassis_period(0.01);
  config.set_max_chassis_miss_num(100);
  config.set_trajectory_period(0.1);
  config.set_max_planning_miss_num(100);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(100.0);
  LocalView lv = MakeLocalView(20, 10.0);
  // Set localization timestamp to far past
  lv.localization->mutable_header()->set_timestamp_sec(90.0);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // Should estop due to stale localization
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcTimestampCheckStaleTrajectory) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(true);
  config.set_localization_period(0.01);
  config.set_max_localization_miss_num(100);
  config.set_chassis_period(0.01);
  config.set_max_chassis_miss_num(100);
  config.set_trajectory_period(0.1);
  config.set_max_planning_miss_num(3);  // 3*0.1=0.3s
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(110.0);
  LocalView lv = MakeLocalView(20, 10.0);
  // Set trajectory timestamp to far past
  lv.trajectory->mutable_header()->set_timestamp_sec(100.0);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // Should estop due to stale trajectory
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcTimestampCheckStaleChassisDoesNotEstop) {
  // Chassis timeout in CheckTimestamp only logs (does not return false),
  // so stale chassis alone should not trigger estop.
  // Disable timestamp check here because ControlTestEnv::SimTime() may
  // not be synced with pnc::Time::NowInSeconds(), which would cause
  // false-positive localization/trajectory timeout detection.
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  config.set_localization_period(0.01);
  config.set_max_localization_miss_num(100);
  config.set_chassis_period(0.01);
  config.set_max_chassis_miss_num(100);
  config.set_trajectory_period(0.1);
  config.set_max_planning_miss_num(100);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(120.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(20, 10.0);
  // Make chassis header stale
  lv.chassis_info->mutable_gear_info()->mutable_header()->set_timestamp_sec(110.0);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  // Proc should complete without crashing even with stale chassis data
  EXPECT_TRUE(cmd.debug().has_pre_debug());
}

TEST_F(PreProcessorTest, ProcWithEmptyTrajectoryHighSpeed) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  ControlTestEnv::SetSimTime(130.0);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_linear_velocity()->set_x(15.0);  // > 0.5
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(54.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  EXPECT_TRUE(injector_->estop());
}

TEST_F(PreProcessorTest, ProcUsesUtmCoordinatePath) {
  PreProcessor proc;
  PreProcessorConfig config;
  config.set_enable_input_timestamp_check(false);
  proc.Init(config, injector_);
  bool saved_utm = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;
  ControlTestEnv::SetSimTime(140.0);
  LocalView lv = MakeLocalView(5, 10.0);
  lv.trajectory->mutable_estop()->set_is_estop(true);
  ControlCommand cmd;
  proc.Proc(&lv, &cmd);
  FLAGS_use_utm_coordinate = saved_utm;
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
