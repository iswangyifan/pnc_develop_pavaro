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
    // Load production config with full wheel_torque_optimizer_config
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::WHEEL_TORQUE_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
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

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig WheelTorqueOptimizerTest::task_config_;

TEST_F(WheelTorqueOptimizerTest, InitWithProductionConfig) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  // Production config has full parameters including resistance_force_table
  bool init_ok = opt.Init(task_config_);
  EXPECT_TRUE(init_ok);
}

TEST_F(WheelTorqueOptimizerTest, ResetIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, ResetAfterInitIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(WheelTorqueOptimizerTest, DoubleInitIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Init(task_config_));
}

TEST_F(WheelTorqueOptimizerTest, ConstructorWithInjector) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  SUCCEED();
}

// Execute requires full environment (TruckStateProvider::Init, sim clock,
// trajectory_analyzer internal state) that is not safely settable in unit
// tests. Execute coverage is provided by integration tests via Control::Proc.

}  // namespace test
}  // namespace control
}  // namespace deepway
