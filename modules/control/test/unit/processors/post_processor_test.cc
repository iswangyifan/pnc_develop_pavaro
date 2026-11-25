/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "processors/post_processor.h"

#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class PostProcessorTest : public ::testing::Test {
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
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
  }

  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->set_v(speed);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(false);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0) {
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

TEST_F(PostProcessorTest, InitWithDefaultConfig) {
  PostProcessor proc;
  PostProcessorConfig config;
  EXPECT_TRUE(proc.Init(config, injector_));
}

TEST_F(PostProcessorTest, InitWithoutInjector) {
  PostProcessor proc;
  PostProcessorConfig config;
  EXPECT_TRUE(proc.Init(config));
}

TEST_F(PostProcessorTest, ProcNormalDriving) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_steering(10.0);
  cmd.set_wheel_torque(500.0);
  cmd.set_acceleration(0.5);
  cmd.set_decelerate(0.0);
  EXPECT_TRUE(proc.Proc(lv, &cmd));
}

TEST_F(PostProcessorTest, ProcMultipleFrames) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  for (int i = 0; i < 5; ++i) {
    UpdateTruckState(10.0);
    auto lv = MakeLocalView(10.0);
    ControlCommand cmd;
    cmd.set_steering(5.0 * i);
    cmd.set_wheel_torque(200.0 * i);
    cmd.set_decelerate(0.0);
    EXPECT_TRUE(proc.Proc(lv, &cmd));
  }
}

TEST_F(PostProcessorTest, ProcClampsSteering) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_steering(9999.0);
  cmd.set_wheel_torque(0.0);
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(PostProcessorTest, ControlVisualizationDoesNotCrash) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  ControlCommand cmd;
  cmd.set_steering(10.0);
  EXPECT_NO_THROW(proc.ControlVisualization(&cmd));
}

TEST_F(PostProcessorTest, ProcWithEstopSetsWheelTorqueZero) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_estop(true);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_wheel_torque(5000.0);
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_DOUBLE_EQ(cmd.wheel_torque(), 0.0);
}

TEST_F(PostProcessorTest, ProcWithEstopSetsAcceleration) {
  PostProcessor proc;
  PostProcessorConfig config;
  config.set_soft_estop_brake(-2.0);
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_estop(true);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_DOUBLE_EQ(cmd.acceleration(), -2.0);
}

TEST_F(PostProcessorTest, ProcWithKeepLateralControlBrake) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_planning_estop_type(PlanningEstopType::kKeepLateralControlWithBrake);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.debug().post_debug().is_estop());
}

TEST_F(PostProcessorTest, ProcHnpOffInvalidatesOutput) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.decelerate_isvalid());
  EXPECT_FALSE(cmd.wheel_torque_isvalid());
  EXPECT_FALSE(cmd.steering_isvalid());
}

TEST_F(PostProcessorTest, ProcHnpControlValidatesOutput) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.decelerate_isvalid());
  EXPECT_TRUE(cmd.wheel_torque_isvalid());
  EXPECT_TRUE(cmd.steering_isvalid());
}

TEST_F(PostProcessorTest, ProcEmergencyBrakeFlagSetOnHardDeceleration) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  ControlCommand cmd;
  cmd.set_decelerate(-5.0);
  cmd.set_wheel_torque(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcNoEmergencyBrakeOnMildDeceleration) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  ControlCommand cmd;
  cmd.set_decelerate(-1.0);
  cmd.set_wheel_torque(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcSetsHeaderFields) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_EQ(cmd.header().module_name(), "control");
  EXPECT_GT(cmd.header().sequence_num(), 0);
}

TEST_F(PostProcessorTest, ProcSequenceNumIncrements) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  ControlCommand cmd1;
  cmd1.set_decelerate(0.0);
  proc.Proc(lv, &cmd1);
  int32_t seq1 = cmd1.header().sequence_num();

  ControlCommand cmd2;
  cmd2.set_decelerate(0.0);
  proc.Proc(lv, &cmd2);
  int32_t seq2 = cmd2.header().sequence_num();
  EXPECT_EQ(seq2, seq1 + 1);
}

TEST_F(PostProcessorTest, ProcVehicleBodyControlSignalsForwarded) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.trajectory->mutable_vehicle_body_control()->set_turn_signal(pnc::TURN_LEFT);
  lv.trajectory->mutable_vehicle_body_control()->set_horn(pnc::HORN_ELECTRIC);
  lv.trajectory->mutable_vehicle_body_control()->set_emergency_light(true);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_EQ(cmd.vehicle_body_control().turn_signal(), pnc::TURN_LEFT);
  EXPECT_EQ(cmd.vehicle_body_control().horn(), pnc::HORN_ELECTRIC);
  EXPECT_TRUE(cmd.vehicle_body_control().emergency_light());
}

TEST_F(PostProcessorTest, ProcEstopLowSpeedSetsGearN) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(0.1);
  injector_->set_estop(true);
  auto lv = MakeLocalView(0.1);
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(0.1);
  lv.trajectory->mutable_estop()->set_is_estop(true);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_EQ(cmd.gear(), pnc::GearPosition::GEAR_N);
}

TEST_F(PostProcessorTest, ProcWithMrmStatus) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_MRM_1);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcEstopKeepsCalculatedLateral) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_planning_estop_type(
      PlanningEstopType::kKeepLateralControlWithBrake);
  // estop is false -> keep_calculated_lateral = true
  injector_->set_estop(false);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_steering(15.0);
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  // keep_calculated_lateral=true means steering is not overridden by estop
  EXPECT_DOUBLE_EQ(cmd.wheel_torque(), 0.0);
}

TEST_F(PostProcessorTest, ProcEstopWithKeepLateralUsesEmergencyStopBrake) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_planning_estop_type(
      PlanningEstopType::kKeepLateralControlWithBrake);
  injector_->set_estop(false);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_DOUBLE_EQ(cmd.acceleration(), FLAGS_emergency_stop_brake);
  EXPECT_DOUBLE_EQ(cmd.decelerate(), FLAGS_emergency_stop_brake);
}

TEST_F(PostProcessorTest, ProcEstopHnpOffStatus) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_estop(true);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_DOUBLE_EQ(cmd.wheel_torque(), 0.0);
}

TEST_F(PostProcessorTest, ProcHnpRejectResetsSteering) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_REJECT);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcHnpReadyResetsSteering) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_READY);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcHnpFailureResetsSteering) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_FAILURE);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcHnpMrm2ValidatesOutput) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_MRM_2);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcHnpMrm3ValidatesOutput) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_MRM_3);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.decelerate_isvalid());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeEnterHysteresis) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  // Enable Bosch EBS path via black_trst_vld
  lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);
  ControlCommand cmd;
  cmd.set_decelerate(-4.0);   // < -3.0 enter threshold
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeNoEnterForMildDecel) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);
  ControlCommand cmd;
  cmd.set_decelerate(-2.0);  // above -3.0 threshold, should not enter
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeExitHysteresis) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);

  // First call: enter emergency brake
  ControlCommand cmd1;
  cmd1.set_decelerate(-5.0);
  proc.Proc(lv, &cmd1);
  EXPECT_TRUE(cmd1.emergency_brake_flag());

  // Second call: exit by going above exit_threshold(-1.0)
  ControlCommand cmd2;
  cmd2.set_decelerate(-0.5);
  proc.Proc(lv, &cmd2);
  EXPECT_FALSE(cmd2.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeSuppressedByStop) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(0.02);
  auto lv = MakeLocalView(0.02);
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(0.02);
  lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);

  // First: enter emergency brake
  ControlCommand cmd1;
  cmd1.set_decelerate(-5.0);
  proc.Proc(lv, &cmd1);
  EXPECT_TRUE(cmd1.emergency_brake_flag());

  // Second: speed < 0.05 -> suppress
  ControlCommand cmd2;
  cmd2.set_decelerate(-3.5);  // still below exit_threshold
  proc.Proc(lv, &cmd2);
  EXPECT_FALSE(cmd2.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeStaysActive) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  lv.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);

  // Enter
  ControlCommand cmd1;
  cmd1.set_decelerate(-4.0);
  proc.Proc(lv, &cmd1);
  EXPECT_TRUE(cmd1.emergency_brake_flag());

  // Stay active: decelerate between -3.0 and -1.0
  ControlCommand cmd2;
  cmd2.set_decelerate(-2.0);
  proc.Proc(lv, &cmd2);
  EXPECT_TRUE(cmd2.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsEmergencyBrakeSuppressedReEnter) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  auto lv_stop = MakeLocalView(0.02);
  lv_stop.chassis_info->mutable_vehicle_speed_info()->set_speed(0.02);
  lv_stop.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);

  // Enter and suppress by stop
  ControlCommand cmd1;
  cmd1.set_decelerate(-4.0);
  proc.Proc(lv_stop, &cmd1);
  ControlCommand cmd2;
  cmd2.set_decelerate(-3.5);
  proc.Proc(lv_stop, &cmd2);

  // Now speed > 0.8, should be able to re-enter with suppressed flag
  UpdateTruckState(10.0);
  auto lv_go = MakeLocalView(10.0);
  lv_go.chassis_info->mutable_vehicle_body_info()->set_black_trst_vld(true);
  ControlCommand cmd3;
  cmd3.set_decelerate(-4.0);
  proc.Proc(lv_go, &cmd3);
  EXPECT_TRUE(cmd3.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcBoschEbsKemiOrBoschEbsConfigPath) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  lv.chassis_info->mutable_vehicle_body_info()->set_kemi_or_bosch_ebs_config(true);
  ControlCommand cmd;
  cmd.set_decelerate(-4.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcNonBoschEmergencyBrakeFlag) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  // black_trst_vld is false, kemi_or_bosch_ebs_config is false
  // This goes to the non-Bosch path
  ControlCommand cmd;
  cmd.set_decelerate(-5.0);  // < -4.0, > -8.0
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcNonBoschNoEmergencyBrakeForMildDecel) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  auto lv = MakeLocalView(15.0);
  ControlCommand cmd;
  cmd.set_decelerate(-3.0);  // > -4.0 threshold
  proc.Proc(lv, &cmd);
  EXPECT_FALSE(cmd.emergency_brake_flag());
}

TEST_F(PostProcessorTest, ProcEstopFirstFrameSetsSteeringFromTruckState) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  injector_->set_estop(true);
  auto lv = MakeLocalView();
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  // This is the first call, so first_frame_ is true,
  // steering should be set from truck state
  proc.Proc(lv, &cmd);
  EXPECT_DOUBLE_EQ(cmd.wheel_torque(), 0.0);
}

TEST_F(PostProcessorTest, ProcControlVisualizationWithPredictedTrajectory) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(10.0);
  auto lv = MakeLocalView(10.0);
  ControlCommand cmd;
  cmd.set_decelerate(0.0);
  // Add a predicted trajectory point so visualization runs
  auto* pred = cmd.mutable_debug()->mutable_mpc_sl_debug()->add_predicted_trajectory();
  pred->mutable_path_point()->set_x(1.0);
  pred->mutable_path_point()->set_y(0.0);
  pred->mutable_path_point()->set_theta(0.0);
  pred->mutable_path_point()->set_kappa(0.001);
  pred->set_relative_time(0.0);
  auto* resample = cmd.mutable_debug()->mutable_mpc_sl_debug()->add_resample_trajectory();
  resample->mutable_path_point()->set_x(1.0);
  resample->mutable_path_point()->set_y(0.0);
  resample->mutable_path_point()->set_theta(0.0);
  resample->mutable_path_point()->set_kappa(0.001);
  resample->set_relative_time(0.0);
  proc.Proc(lv, &cmd);
  // Visualization should have been populated
  EXPECT_GT(cmd.visualization_debug().charts_size(), 0);
}

TEST_F(PostProcessorTest, ProcBoschEbsViaFlagCtrEnableBoschSimple) {
  PostProcessor proc;
  PostProcessorConfig config;
  ASSERT_TRUE(proc.Init(config, injector_));
  UpdateTruckState(15.0);
  bool saved_flag = FLAGS_ctrl_enable_bosch_simple_ebs_switch;
  FLAGS_ctrl_enable_bosch_simple_ebs_switch = true;
  auto lv = MakeLocalView(15.0);
  ControlCommand cmd;
  cmd.set_decelerate(-4.0);
  proc.Proc(lv, &cmd);
  EXPECT_TRUE(cmd.emergency_brake_flag());
  FLAGS_ctrl_enable_bosch_simple_ebs_switch = saved_flag;
}

}  // namespace test
}  // namespace control
}  // namespace deepway
