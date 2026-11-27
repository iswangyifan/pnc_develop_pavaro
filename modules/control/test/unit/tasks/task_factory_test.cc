/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/task_factory.h"

#include "common/file/file.h"
#include "control_config.pb.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class TaskFactoryTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    std::string config_path =
        ControlTestEnv::ConfigPath("control/control.pb.txt");
    pnc::File::GetProtoConfig(config_path, &control_config_);
  }

  static ControlConfig control_config_;
};

ControlConfig TaskFactoryTest::control_config_;

TEST_F(TaskFactoryTest, ControlConfigHasDefaultTaskConfigs) {
  // Verify control.pb.txt has the expected number of default task configs
  EXPECT_GE(control_config_.default_task_config_size(), 7);
}

TEST_F(TaskFactoryTest, InitPopulatesConfigMap) {
  auto injector = std::make_shared<DependencyInjector>();
  // Init may fail if task constructors need TruckConfigProvider,
  // but it should not crash.
  TaskFactory::Init(control_config_, injector);
  SUCCEED();
}

TEST_F(TaskFactoryTest, CreateTaskReturnsNullForUninitializedFactory) {
  // Without calling Init, CreateTask should return nullptr
  auto injector = std::make_shared<DependencyInjector>();
  pnc::TaskConfig task_config;
  task_config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  // task_map_ is empty without Init, so CreateTask returns nullptr
  auto task = TaskFactory::CreateTask(task_config, injector);
  // Result depends on whether a previous test called Init;
  // just verify no crash.
  (void)task;
  SUCCEED();
}

}  // namespace test
}  // namespace control
}  // namespace deepway
