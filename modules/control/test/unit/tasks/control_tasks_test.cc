/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "tasks/lat_controller.h"
#include "tasks/lon_controller.h"
#include "tasks/mass_identification.h"
#include "tasks/mpc_optimizer.h"
#include "tasks/mpc_sl_optimizer.h"
#include "tasks/steer_angle_optimizer.h"
#include "tasks/wheel_torque_optimizer.h"
#include "tasks/task_factory.h"

namespace deepway {
namespace control {
namespace test {

// These tests verify basic API contracts with empty/default configs.
// Full Execute coverage is in the individual *_test.cc files.

TEST(ControlTaskTest, MpcOptimizerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  MpcOptimizer task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MpcOptimizerDisabledExecuteReturnsTrue) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  config.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(false);
  MpcOptimizer task(config, std::make_shared<DependencyInjector>());
  // Without Init, config_ defaults to disabled → Execute returns true
  LocalView local_view;
  ControlCommand command;
  EXPECT_TRUE(task.Execute(local_view, &command));
}

TEST(ControlTaskTest, MpcSlOptimizerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_SL_OPTIMIZER);
  MpcSlOptimizer task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MpcSlOptimizerDisabledExecuteReturnsTrue) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_SL_OPTIMIZER);
  config.mutable_mpc_sl_optimizer_config()
      ->set_enable_mpc_sl_optimizer_task(false);
  MpcSlOptimizer task(config, std::make_shared<DependencyInjector>());
  LocalView local_view;
  ControlCommand command;
  EXPECT_TRUE(task.Execute(local_view, &command));
}

TEST(ControlTaskTest, LonControllerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LON_CONTROLLER);
  LonController task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, LatControllerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LAT_CONTROLLER);
  LatController task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MassIdentificationResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MASS_IDENTIFICATION);
  MassIdentification task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MassIdentificationDisabledResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MASS_IDENTIFICATION);
  config.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(false);
  MassIdentification task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, SteerAngleOptimizerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::STEER_ANGLE_OPTIMIZER);
  SteerAngleOptimizer task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, WheelTorqueOptimizerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER);
  WheelTorqueOptimizer task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MpcOptimizerConstructorDoesNotCrash) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  MpcOptimizer task(config, injector);
  SUCCEED();
}

TEST(ControlTaskTest, SteerAngleOptimizerConstructorDoesNotCrash) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::STEER_ANGLE_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  SteerAngleOptimizer task(config, injector);
  SUCCEED();
}

TEST(ControlTaskTest, WheelTorqueOptimizerConstructorDoesNotCrash) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  WheelTorqueOptimizer task(config, injector);
  SUCCEED();
}

// Test Task::name() method for coverage
TEST(ControlTaskTest, TaskNameMethodReturnsCorrectType) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LAT_CONTROLLER);
  auto injector = std::make_shared<DependencyInjector>();
  LatController task(config, injector);
  EXPECT_EQ(task.name(), "LAT_CONTROLLER");
}

TEST(ControlTaskTest, TaskNameMethodForLonController) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LON_CONTROLLER);
  auto injector = std::make_shared<DependencyInjector>();
  LonController task(config, injector);
  EXPECT_EQ(task.name(), "LON_CONTROLLER");
}

TEST(ControlTaskTest, TaskNameMethodForMassIdentification) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MASS_IDENTIFICATION);
  auto injector = std::make_shared<DependencyInjector>();
  MassIdentification task(config, injector);
  EXPECT_EQ(task.name(), "MASS_IDENTIFICATION");
}

TEST(ControlTaskTest, TaskNameMethodForMpcOptimizer) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  MpcOptimizer task(config, injector);
  EXPECT_EQ(task.name(), "MPC_OPTIMIZER");
}

TEST(ControlTaskTest, TaskNameMethodForMpcSlOptimizer) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_SL_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  MpcSlOptimizer task(config, injector);
  EXPECT_EQ(task.name(), "MPC_SL_OPTIMIZER");
}

TEST(ControlTaskTest, TaskNameMethodForSteerAngleOptimizer) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::STEER_ANGLE_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  SteerAngleOptimizer task(config, injector);
  EXPECT_EQ(task.name(), "STEER_ANGLE_OPTIMIZER");
}

TEST(ControlTaskTest, TaskNameMethodForWheelTorqueOptimizer) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::WHEEL_TORQUE_OPTIMIZER);
  auto injector = std::make_shared<DependencyInjector>();
  WheelTorqueOptimizer task(config, injector);
  EXPECT_EQ(task.name(), "WHEEL_TORQUE_OPTIMIZER");
}

// Test Task::Config() method for coverage
TEST(ControlTaskTest, TaskConfigMethodReturnsConfig) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LAT_CONTROLLER);
  auto injector = std::make_shared<DependencyInjector>();
  LatController task(config, injector);
  const auto& returned_config = task.Config();
  EXPECT_EQ(returned_config.task_type(), pnc::TaskType::LAT_CONTROLLER);
}

}  // namespace test
}  // namespace control
}  // namespace deepway
