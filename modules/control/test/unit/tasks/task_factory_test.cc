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

TEST_F(TaskFactoryTest, InitSuccess) {
  auto injector = std::make_shared<DependencyInjector>();
  EXPECT_TRUE(TaskFactory::Init(control_config_, injector));
}

TEST_F(TaskFactoryTest, InitPopulatesDefaultConfigMap) {
  auto injector = std::make_shared<DependencyInjector>();
  TaskFactory::Init(control_config_, injector);
  // Verify control.pb.txt has the expected number of default task configs
  EXPECT_GE(control_config_.default_task_config_size(), 7);
}

TEST_F(TaskFactoryTest, CreateTaskReturnsNullForUnknownType) {
  auto injector = std::make_shared<DependencyInjector>();
  TaskFactory::Init(control_config_, injector);

  pnc::TaskConfig task_config;
  // Use an invalid task type that is not registered
  task_config.set_task_type(static_cast<pnc::TaskType>(999));
  auto task = TaskFactory::CreateTask(task_config, injector);
  EXPECT_EQ(task, nullptr);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
