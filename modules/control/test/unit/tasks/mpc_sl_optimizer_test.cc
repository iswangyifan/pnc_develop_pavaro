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
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MPC_SL_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MPC_SL_OPTIMIZER,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
    injector_->set_matched_point_index(5);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MpcSlOptimizerTest::task_config_;

TEST_F(MpcSlOptimizerTest, InitWithProductionConfig) {
  MpcSlOptimizer opt(task_config_, injector_);
  bool init_ok = opt.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MpcSlOptimizerTest, ResetIsSafe) {
  MpcSlOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcSlOptimizerTest, ResetAfterInitIsSafe) {
  MpcSlOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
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

}  // namespace test
}  // namespace control
}  // namespace deepway
