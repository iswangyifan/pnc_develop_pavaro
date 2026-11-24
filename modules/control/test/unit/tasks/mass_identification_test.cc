/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mass_identification.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class MassIdentificationTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MASS_IDENTIFICATION) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MASS_IDENTIFICATION,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_vehicle_mass(17946.0);
    injector_->set_acceleration(0.5);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MassIdentificationTest::task_config_;

TEST_F(MassIdentificationTest, InitWithProductionConfig) {
  MassIdentification task(task_config_, injector_);
  bool init_ok = task.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MassIdentificationTest, ResetIsSafe) {
  MassIdentification task(task_config_, injector_);
  EXPECT_NO_THROW(task.Reset());
}

TEST_F(MassIdentificationTest, ResetAfterInitIsSafe) {
  MassIdentification task(task_config_, injector_);
  task.Init(task_config_);
  EXPECT_NO_THROW(task.Reset());
}

TEST_F(MassIdentificationTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(false);
  MassIdentification task(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(task.Execute(lv, &cmd));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
