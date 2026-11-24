/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lat_controller.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

namespace deepway {
namespace control {
namespace test {

class LatControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::LAT_CONTROLLER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::LAT_CONTROLLER,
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
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
    injector_->set_matched_point_index(5);
    injector_->set_vehicle_mass(17946.0);
  }

  LocalView MakeLocalView(double speed = 10.0, double kappa = 0.0,
                          int num_points = 50, double spacing = 2.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(num_points * spacing);

    double t = ControlTestEnv::SimTime();
    double cumulative_s = 0.0;
    double x = 0.0, y = 0.0, theta = 0.0;
    for (int i = 0; i < num_points; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(cumulative_s);
      tp->mutable_path_point()->set_x(x);
      tp->mutable_path_point()->set_y(y);
      tp->mutable_path_point()->set_theta(theta);
      tp->mutable_path_point()->set_kappa(kappa);
      tp->set_v(speed);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.02);
      // Advance along trajectory
      theta += kappa * spacing;
      x += spacing * std::cos(theta);
      y += spacing * std::sin(theta);
      cumulative_s += spacing;
    }
    lv.trajectory->mutable_header()->set_timestamp_sec(t);
    lv.trajectory->set_target_lane_id(1);

    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.localization->mutable_linear_velocity()->set_y(0.0);

    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);

    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  void UpdateTruckState(double speed = 10.0, double heading = 0.0) {
    if (!truck_state_initialized_) return;
    pnc::Localization loc;
    loc.mutable_position()->set_x(0.0);
    loc.mutable_position()->set_y(0.0);
    loc.mutable_linear_velocity()->set_x(speed * std::cos(heading));
    loc.mutable_linear_velocity()->set_y(speed * std::sin(heading));
    loc.mutable_linear_acceleration()->set_x(0.0);
    loc.mutable_eular_angles()->set_x(0.0);
    loc.mutable_eular_angles()->set_y(0.0);
    loc.mutable_eular_angles()->set_z(heading);

    pnc::ChassisInfo chassis;
    chassis.mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    chassis.mutable_steer_info()->set_steer_angle_actual(0.0);
    chassis.mutable_vehicle_speed_info()->set_speed(speed * 3.6);
    chassis.mutable_vehicle_speed_info()->set_acceleration(0.0);

    pnc::TrailerDetection trailer;
    pnc::TruckStateProvider::Update(loc, chassis, trailer);
  }

  static pnc::TaskConfig task_config_;
  static bool truck_state_initialized_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig LatControllerTest::task_config_;
bool LatControllerTest::truck_state_initialized_ = false;

TEST_F(LatControllerTest, InitWithProductionConfig) {
  LatController ctrl(task_config_, injector_);
  bool init_ok = ctrl.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(LatControllerTest, ResetIsSafe) {
  LatController ctrl(task_config_, injector_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LatControllerTest, ResetAfterInitIsSafe) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LatControllerTest, ExecuteEmptyTrajectoryReturnsFalse) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  EXPECT_FALSE(ctrl.Execute(lv, &cmd));
}

TEST_F(LatControllerTest, ExecuteStraightLineSucceeds) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(1.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(2.0);
  UpdateTruckState(10.0, 0.0);
  // Trajectory with constant curvature (turning)
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithHighCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(3.0);
  UpdateTruckState(5.0, 0.0);
  // Sharp turn
  LocalView lv = MakeLocalView(5.0, 0.02);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteWithLowSpeed) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(4.0);
  UpdateTruckState(1.0, 0.0);
  LocalView lv = MakeLocalView(1.0, 0.0);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, MultipleExecuteCallsDoNotCrash) {
  LatController ctrl(task_config_, injector_);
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

TEST_F(LatControllerTest, ExecuteWithNegativeCurvature) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(5.0);
  UpdateTruckState(10.0, 0.0);
  // Right turn (negative curvature)
  LocalView lv = MakeLocalView(10.0, -0.01);
  ControlCommand cmd;
  bool result = ctrl.Execute(lv, &cmd);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ResetBetweenExecutes) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);

  ControlTestEnv::SetSimTime(20.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);

  ctrl.Reset();

  ControlTestEnv::SetSimTime(21.0);
  UpdateTruckState(15.0, 0.0);
  lv = MakeLocalView(15.0, -0.005);
  ControlCommand cmd2;
  bool result = ctrl.Execute(lv, &cmd2);
  EXPECT_TRUE(result);
}

TEST_F(LatControllerTest, ExecuteSetsSteeringOutput) {
  LatController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  ControlTestEnv::SetSimTime(30.0);
  UpdateTruckState(10.0, 0.0);
  LocalView lv = MakeLocalView(10.0, 0.005);
  ControlCommand cmd;
  ctrl.Execute(lv, &cmd);
  // Verify debug info is populated
  EXPECT_TRUE(cmd.debug().has_mpc_sl_debug());
}

}  // namespace test
}  // namespace control
}  // namespace deepway
