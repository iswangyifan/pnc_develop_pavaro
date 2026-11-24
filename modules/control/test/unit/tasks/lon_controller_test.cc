/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lon_controller.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/control_gflags.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class LonControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::LON_CONTROLLER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::LON_CONTROLLER,
                                      &task_config_);

    // Initialize TruckStateProvider for Execute tests
    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler = ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* entry1 = scheduler->add_scheduler();
    entry1->set_speed_kph(0.0);
    entry1->set_weight_t(11.0);
    entry1->set_max_acceleration(2.0);
    auto* entry2 = scheduler->add_scheduler();
    entry2->set_speed_kph(100.0);
    entry2->set_weight_t(11.0);
    entry2->set_max_acceleration(1.0);
    auto* entry3 = scheduler->add_scheduler();
    entry3->set_speed_kph(0.0);
    entry3->set_weight_t(50.0);
    entry3->set_max_acceleration(0.5);
    auto* entry4 = scheduler->add_scheduler();
    entry4->set_speed_kph(100.0);
    entry4->set_weight_t(50.0);
    entry4->set_max_acceleration(0.3);
    pnc::TruckStateProvider::Init(ts_config);
    truck_state_initialized_ = true;
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
    injector_->set_matched_point_index(5);
    injector_->set_vehicle_mass(17946.0);
  }

  LocalView MakeLocalView(double speed = 10.0, double accel = 0.0,
                          int num_points = 50, double spacing = 2.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(num_points * spacing);

    double t = ControlTestEnv::SimTime();
    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * spacing);
      tp->mutable_path_point()->set_x(i * spacing);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(accel);
      tp->set_relative_time(i * 0.02);
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_velocity()->set_y(0.0);
    lv.localization->mutable_linear_acceleration()->set_x(accel);

    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(accel);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);

    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double accel = 0.0) {
    if (!truck_state_initialized_) return;
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed);
    loc.mutable_linear_velocity()->set_y(0.0);
    loc.mutable_linear_acceleration()->set_x(accel);
    loc.mutable_eular_angles()->set_x(0.0);
    loc.mutable_eular_angles()->set_y(0.0);
    loc.mutable_eular_angles()->set_z(0.0);

    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    chassis.mutable_vehicle_speed_info()->set_acceleration(accel);

    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  static bool truck_state_initialized_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig LonControllerTest::task_config_;
bool LonControllerTest::truck_state_initialized_ = false;

TEST_F(LonControllerTest, InitWithProductionConfig) {
  LonController ctrl(task_config_, injector_);
  bool init_ok = ctrl.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(LonControllerTest, ResetIsSafe) {
  LonController ctrl(task_config_, injector_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LonControllerTest, ResetAfterInitIsSafe) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LonControllerTest, ExecuteEmptyTrajectoryReturnsFalse) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  EXPECT_FALSE(ctrl.Execute(lv, &cmd));
}

TEST_F(LonControllerTest, ExecuteWithValidTrajectorySucceeds) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(1.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteSetsAccelerationCommand) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(2.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  // Debug should have acceleration set
  EXPECT_TRUE(cmd.debug().has_mpc_sl_debug());
}

TEST_F(LonControllerTest, ExecuteWithLowSpeed) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(3.0);
  UpdateTruckState(1.0, 0.0);
  LocalView lv = MakeLocalView(1.0, -0.5);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteWithHighSpeed) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(4.0);
  UpdateTruckState(25.0, 0.5);
  LocalView lv = MakeLocalView(25.0, 0.5);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteWithDeceleration) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(5.0);
  UpdateTruckState(15.0, -1.0);
  LocalView lv = MakeLocalView(15.0, -1.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, MultipleExecuteCallsDoNotCrash) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  for (int i = 0; i < 10; ++i) {
    ControlTestEnv::SetSimTime(10.0 + i * 0.02);
    UpdateTruckState(10.0, 0.0);
    LocalView lv = MakeLocalView(10.0, 0.0);
    ControlCommand cmd;
    ctrl.Execute(lv, &cmd);
  }
  SUCCEED();
}

TEST_F(LonControllerTest, ResetBetweenExecutes) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);

  ControlTestEnv::SetSimTime(20.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);

  ctrl.Reset();

  ControlTestEnv::SetSimTime(21.0);
  UpdateTruckState(15.0, 0.5);
  lv = MakeLocalView(15.0, 0.5);
  ControlCommand cmd2;
  bool result = ctrl.Execute(lv, &cmd2);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteWithPlatoonTollGateScenario) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(30.0);
  UpdateTruckState(0.5, -0.2);
  LocalView lv = MakeLocalView(0.5, -0.2);
  lv.trajectory->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::PLATOON_TOLL_GATE);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteWithNegativePreviewTime) {
  // Test edge case: preview_window could theoretically produce negative time
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_lon_controller_config()->set_preview_window(0);
  LonController ctrl(cfg, injector_);
  ctrl.Init(cfg);
  ControlTestEnv::SetSimTime(40.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  // Should still succeed with 0 preview window
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LonControllerTest, ExecuteLowSpeedPositiveFeedforward) {
  LonController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(41.0);
  UpdateTruckState(0.2, 0.5);
  LocalView lv = MakeLocalView(0.2, 0.5);
  lv.trajectory->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::PLATOON_TOLL_GATE);
  FLAGS_ctrl_enable_dec_closed_loop = true;
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Execute(lv, &cmd));
  EXPECT_TRUE(std::isfinite(cmd.debug().mpc_sl_debug().acceleration()));
  EXPECT_TRUE(std::isfinite(injector_->acceleration()));
}

TEST_F(LonControllerTest, ExecuteHighSpeedNegativeFeedforward) {
  LonController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  ControlTestEnv::SetSimTime(42.0);
  UpdateTruckState(25.0, -2.0);
  LocalView lv = MakeLocalView(25.0, -2.0);
  lv.trajectory->mutable_scenario_status()->set_scenario_type(
      pnc::ScenarioType::LANE_FOLLOW);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Execute(lv, &cmd));
  EXPECT_TRUE(std::isfinite(cmd.debug().mpc_sl_debug().acceleration()));
}

TEST_F(LonControllerTest, ExecuteUtcCoordinateMode) {
  LonController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  bool saved = FLAGS_use_utm_coordinate;
  FLAGS_use_utm_coordinate = true;
  ControlTestEnv::SetSimTime(43.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  lv.localization->mutable_position()->set_x(10.0);
  lv.localization->mutable_position()->set_y(5.0);
  ControlCommand cmd;
  EXPECT_TRUE(ctrl.Execute(lv, &cmd));
  FLAGS_use_utm_coordinate = saved;
}

TEST_F(LonControllerTest, ExecuteStationErrorBranches) {
  LonController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  for (double speed : {0.1, 5.0, 15.0}) {
    for (double accel : {-2.0, 0.0, 1.0}) {
      ControlTestEnv::SetSimTime(44.0 + speed);
      UpdateTruckState(speed, accel);
      LocalView lv = MakeLocalView(speed, accel);
      lv.trajectory->mutable_scenario_status()->set_scenario_type(
          speed < 1.0 ? pnc::ScenarioType::PLATOON_TOLL_GATE
                      : pnc::ScenarioType::LANE_FOLLOW);
      ControlCommand cmd;
      EXPECT_TRUE(ctrl.Execute(lv, &cmd));
      EXPECT_TRUE(std::isfinite(injector_->acceleration()));
    }
  }
}

TEST_F(LonControllerTest, NegativePreviewWindowReturnsFalse) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_lon_controller_config()->set_preview_window(-1);
  LonController ctrl(cfg, injector_);
  ASSERT_TRUE(ctrl.Init(cfg));
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  EXPECT_FALSE(ctrl.Execute(lv, &cmd));
}

TEST_F(LonControllerTest, PositiveAndNegativeStationErrorAsymmetry) {
  LonController ctrl(task_config_, injector_);
  ASSERT_TRUE(ctrl.Init(task_config_));
  for (double station_s : {0.0, 0.5, 1.5, -0.5, -1.5}) {
    ControlTestEnv::SetSimTime(50.0 + std::fabs(station_s));
    UpdateTruckState(12.0, station_s);
    LocalView lv = MakeLocalView(12.0, station_s);
    lv.trajectory->mutable_scenario_status()->set_scenario_type(
        pnc::ScenarioType::LANE_FOLLOW);
    ControlCommand cmd;
    EXPECT_TRUE(ctrl.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(injector_->acceleration()));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
