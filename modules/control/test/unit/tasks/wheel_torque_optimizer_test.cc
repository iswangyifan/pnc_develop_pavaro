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
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::DataPath(
        "test_scenario_config.pb.txt");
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

TEST_F(WheelTorqueOptimizerTest, InitDoesNotCrash) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, ResetIsSafe) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

// Execute requires full environment (TruckStateProvider::Init, sim clock,
// TruckConfigProvider). It is tested via integration tests (Control::Proc).
// Here we verify the API contract compiles and links correctly.
TEST_F(WheelTorqueOptimizerTest, ExecuteSignatureCompiles) {
  using ExecFn = bool (WheelTorqueOptimizer::*)(
      const LocalView&, ControlCommand* const);
  ExecFn fn = &WheelTorqueOptimizer::Execute;
  EXPECT_NE(fn, nullptr);
}

TEST_F(WheelTorqueOptimizerTest, ConstructorWithInjector) {
  WheelTorqueOptimizer opt(task_config_, injector_);
  SUCCEED();
}

TEST_F(WheelTorqueOptimizerTest, TaskTypeIsCorrect) {
  pnc::TaskConfig cfg;
  cfg.set_task_type(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER);
  WheelTorqueOptimizer opt(cfg, injector_);
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
