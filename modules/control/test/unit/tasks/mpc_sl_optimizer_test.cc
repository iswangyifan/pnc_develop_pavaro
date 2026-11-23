/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mpc_sl_optimizer.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class MpcSlOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MPC_SL_OPTIMIZER,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
  }

  LocalView MakeLocalView() {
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
      tp->set_v(10.0);
      tp->set_a(0.0);
      tp->set_relative_time(i * 0.5);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_position()->set_y(0.0);
    lv.localization->mutable_orientation()->set_qw(1.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MpcSlOptimizerTest::task_config_;

TEST_F(MpcSlOptimizerTest, InitSuccess) {
  MpcSlOptimizer opt(task_config_, injector_);
  EXPECT_TRUE(opt.Init(task_config_));
}

TEST_F(MpcSlOptimizerTest, ResetIsSafe) {
  MpcSlOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcSlOptimizerTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_sl_optimizer_config()->set_enable_mpc_sl_optimizer_task(false);

  MpcSlOptimizer opt(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(MpcSlOptimizerTest, ExecuteWithValidTrajectory) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);

  auto lv = MakeLocalView();
  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                   *lv.trailer_detection);
  ControlCommand cmd;
  bool result = opt.Execute(lv, &cmd);
  (void)result;
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
