/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/wheel_torque_optimizer.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class WheelTorqueOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    // Load full scenario config that contains resistance_force_table.
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::DataPath(
        "test_scenario_config.pb.txt");
    pnc::File::GetProtoConfig(path, &scenario_config);
    for (const auto& stage : scenario_config.stage_config()) {
      for (const auto& task : stage.task_config()) {
        if (task.task_type() == pnc::TaskType::WHEEL_TORQUE_OPTIMIZER) {
          task_config_ = task;
          return;
        }
      }
    }
    // Fallback to default if not found in scenario config
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_vehicle_mass(17946.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
  }

  LocalView MakeLocalView(double speed = 10.0, double acc = 0.0) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 20; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 5.0);
      tp->mutable_path_point()->set_x(i * 5.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(speed);
      tp->set_a(acc);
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
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(acc);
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

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig WheelTorqueOptimizerTest::task_config_;

TEST_F(WheelTorqueOptimizerTest, InitSuccess) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  EXPECT_TRUE(opt.Init(task_config_));
}

TEST_F(WheelTorqueOptimizerTest, ResetIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, ExecuteWithEmptyTrajectory) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ExecuteNormalDriving) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  auto lv = MakeLocalView(10.0, 0.0);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ExecuteDeceleration) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  auto lv = MakeLocalView(10.0, -1.0);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ExecuteLowSpeedStop) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  auto lv = MakeLocalView(0.1, 0.0);
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ExecuteMultipleFrames) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  ASSERT_TRUE(opt.Init(task_config_));

  for (int i = 0; i < 5; ++i) {
    auto lv = MakeLocalView(10.0, 0.0);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                     *lv.trailer_detection);
    ControlCommand cmd;
    opt.Execute(lv, &cmd);
  }
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
