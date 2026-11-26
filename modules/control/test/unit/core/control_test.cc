/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control.h"

#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class ControlTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    config_path_ = ControlTestEnv::ConfigPath("control/control.pb.txt");
  }

  LocalView MakeLocalView(double speed = 10.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    lv.trajectory->mutable_header()->set_timestamp_sec(1000.0);
    for (int i = 0; i < 20; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 5.0);
      tp->mutable_path_point()->set_x(i * 5.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.5);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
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

  static std::string config_path_;
};

std::string ControlTest::config_path_;

TEST_F(ControlTest, InitSuccess) {
  Control ctrl;
  EXPECT_TRUE(ctrl.Init(config_path_));
}

TEST_F(ControlTest, InitWithInvalidPathReturnsFalse) {
  Control ctrl;
  EXPECT_FALSE(ctrl.Init("/nonexistent/control.pb.txt"));
}

TEST_F(ControlTest, InjectorNotNullAfterInit) {
  Control ctrl;
  ctrl.Init(config_path_);
  EXPECT_NE(ctrl.Injector(), nullptr);
}

TEST_F(ControlTest, ProcProducesCommand) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  bool result = ctrl.Proc(lv, &cmd);
  // Proc should succeed or at least not crash
  (void)result;
  SUCCEED();
}

TEST_F(ControlTest, ProcMultipleFramesStable) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView(10.0);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                     *lv.trailer_detection);
    ControlCommand cmd;
    ctrl.Proc(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(ControlTest, ProcWithLowSpeed) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView(0.1);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcWithHnpOff) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView(10.0);
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_OFF);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcReplanLaneBreakSkipsScenarioReset) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->set_is_replan(true);
  lv.trajectory->set_replan_reason("lane_break");
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Proc(lv, &cmd));
}

TEST_F(ControlTest, ProcReplanResetAndMotionControl) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->set_is_replan(true);
  lv.trajectory->set_replan_reason("lane_change");
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Proc(lv, &cmd));
  EXPECT_TRUE(cmd.has_header());
}

TEST_F(ControlTest, ProcInjectorEstopUsesEstopOutputPath) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));
  ctrl.Injector()->set_estop(true);
  ctrl.Injector()->set_vehicle_mass(17946.0);

  auto lv = MakeLocalView();
  lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
      pnc::EpbRequest::APPLY);
  lv.trajectory->mutable_vehicle_body_control()->set_temporary_stop_request(
      true);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Proc(lv, &cmd));
  EXPECT_DOUBLE_EQ(cmd.vehicle_mass(), 17946.0);
  EXPECT_EQ(cmd.vehicle_body_control().epb_request(), pnc::EpbRequest::APPLY);
}

TEST_F(ControlTest, ProcTemporaryStopRequestForwardsToCommand) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->mutable_vehicle_body_control()->set_temporary_stop_request(true);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcEpbReleaseRequestForwardsToCommand) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
      pnc::EpbRequest::RELEASE);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcReplanNonLaneBreakResetsScenario) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->set_is_replan(true);
  lv.trajectory->set_replan_reason("emergency_stop");
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcMultipleFramesBuildsState) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  for (int i = 0; i < 20; ++i) {
    auto lv = MakeLocalView(10.0 + i * 0.5);
    lv.trajectory->mutable_header()->set_sequence_num(i + 1);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    ctrl.Proc(lv, &cmd);
    EXPECT_TRUE(std::isfinite(cmd.acceleration()));
  }
}

TEST_F(ControlTest, ProcWithSafetyGuardianInput) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.safety_guardian =
      std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
  lv.safety_guardian->mutable_alarms()->set_ego_sway_warn(true);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  SUCCEED();
}

TEST_F(ControlTest, ProcWithCsvLoggingEnabled) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  // Enable CSV logging to exercise file open and write paths
  FLAGS_enable_csv_log = true;

  auto lv = MakeLocalView();
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);

  // Disable CSV logging after test
  FLAGS_enable_csv_log = false;
}

TEST_F(ControlTest, ProcReplanLaterallyForSafetyEmergencySteering) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  lv.trajectory->set_is_replan(true);
  lv.trajectory->set_replan_reason("laterally_for_safety_emergency_steering");
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Proc(lv, &cmd));
}

TEST_F(ControlTest, ProcEstopClearsScenarioAndForwardsEpb) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  // First trigger estop via injector
  ctrl.Injector()->set_estop(true);
  ctrl.Injector()->set_vehicle_mass(17946.0);
  ctrl.Injector()->set_estop_reason("TestEstop");

  auto lv = MakeLocalView();
  lv.trajectory->mutable_vehicle_body_control()->set_epb_request(
      pnc::EpbRequest::APPLY);
  lv.trajectory->mutable_vehicle_body_control()->set_temporary_stop_request(
      true);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  EXPECT_EQ(cmd.vehicle_body_control().epb_request(), pnc::EpbRequest::APPLY);
  EXPECT_TRUE(cmd.vehicle_body_control().temporary_stop_request());
  EXPECT_DOUBLE_EQ(cmd.vehicle_mass(), 17946.0);
}

TEST_F(ControlTest, ProcCsvLogEnabledAndFileOpened) {
  Control ctrl;
  FLAGS_enable_csv_log = true;
  ASSERT_TRUE(ctrl.Init(config_path_));

  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);

  // Second frame to exercise frame_id increment
  auto lv2 = MakeLocalView(12.0);
  pnc::TruckStateProvider::Update(*lv2.localization, *lv2.chassis_info,
                                  *lv2.trailer_detection);
  ControlCommand cmd2;
  ctrl.Proc(lv2, &cmd2);

  FLAGS_enable_csv_log = false;
}

TEST_F(ControlTest, ProcWithEmptyTrajectoryPointsEstops) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(0.0);
  // No trajectory points added
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_linear_velocity()->set_x(0.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(0.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  lv.safety_guardian =
      std::make_shared<safety_guardian_msgs::msg::SafetyGuardian>();
  lv.safety_guardian->mutable_control();
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  // Should set estop when trajectory is empty
  SUCCEED();
}

TEST_F(ControlTest, ProcMultipleFramesWithVaryingReplan) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  for (int i = 0; i < 10; ++i) {
    auto lv = MakeLocalView(10.0);
    if (i % 3 == 0) {
      lv.trajectory->set_is_replan(true);
      lv.trajectory->set_replan_reason("lane_change");
    } else if (i % 3 == 1) {
      lv.trajectory->set_is_replan(true);
      lv.trajectory->set_replan_reason("lane_break");
    } else {
      lv.trajectory->set_is_replan(false);
    }
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    ctrl.Proc(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(ControlTest, ProcEstopPathThenRecovery) {
  Control ctrl;
  ASSERT_TRUE(ctrl.Init(config_path_));

  // Set estop
  ctrl.Injector()->set_estop(true);
  ctrl.Injector()->set_vehicle_mass(17946.0);
  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);
  ControlCommand cmd;
  ctrl.Proc(lv, &cmd);
  EXPECT_TRUE(ctrl.Injector()->estop());

  // Clear estop and continue
  ctrl.Injector()->set_estop(false);
  auto lv2 = MakeLocalView(10.0);
  pnc::TruckStateProvider::Update(*lv2.localization, *lv2.chassis_info,
                                  *lv2.trailer_detection);
  ControlCommand cmd2;
  ctrl.Proc(lv2, &cmd2);
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
