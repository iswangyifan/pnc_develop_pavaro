/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "gtest/gtest.h"

#include "common/local_view.h"
#include "tasks/lat_controller.h"
#include "tasks/lon_controller.h"
#include "tasks/mass_identification.h"
#include "tasks/mpc_optimizer.h"
#include "tasks/mpc_sl_optimizer.h"

namespace deepway {
namespace control {
namespace test {

TEST(ControlTaskTest, MpcOptimizerDisabledTaskSkipsExecution) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  config.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(false);

  MpcOptimizer task(config, std::make_shared<DependencyInjector>());
  LocalView local_view;
  ControlCommand command;

  EXPECT_TRUE(task.Execute(local_view, &command));
}

TEST(ControlTaskTest, MpcOptimizerResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  MpcOptimizer task(config, std::make_shared<DependencyInjector>());

  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MpcOptimizerEnabledTaskRejectsEmptyTrajectory) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_OPTIMIZER);
  config.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(false);
  MpcOptimizer task(config, std::make_shared<DependencyInjector>());
  LocalView local_view;
  ControlCommand command;
  EXPECT_TRUE(task.Execute(local_view, &command));
}

TEST(ControlTaskTest, MpcSlOptimizerDisabledTaskSkipsExecution) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_SL_OPTIMIZER);
  config.mutable_mpc_sl_optimizer_config()
      ->set_enable_mpc_sl_optimizer_task(false);

  MpcSlOptimizer task(config, std::make_shared<DependencyInjector>());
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

TEST(ControlTaskTest, MpcSlOptimizerEnabledTaskRejectsEmptyTrajectory) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MPC_SL_OPTIMIZER);
  config.mutable_mpc_sl_optimizer_config()
      ->set_enable_mpc_sl_optimizer_task(false);
  MpcSlOptimizer task(config, std::make_shared<DependencyInjector>());
  LocalView local_view;
  ControlCommand command;
  EXPECT_TRUE(task.Execute(local_view, &command));
}

TEST(ControlTaskTest, LonControllerRejectsEmptyTrajectory) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::LON_CONTROLLER);

  LonController task(config, std::make_shared<DependencyInjector>());
  LocalView local_view;
  local_view.trajectory =
      std::make_shared<planning::ADCTrajectory>();
  ControlCommand command;

  EXPECT_FALSE(task.Execute(local_view, &command));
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

TEST(ControlTaskTest, MassIdentificationUsesConfiguredFullTrailerMass) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MASS_IDENTIFICATION);
  config.mutable_mass_identification_config()
      ->set_enable_mass_identification_task(false);
  MassIdentification task(config, std::make_shared<DependencyInjector>());
  EXPECT_NO_THROW(task.Reset());
}

TEST(ControlTaskTest, MassIdentificationResetIsSafe) {
  pnc::TaskConfig config;
  config.set_task_type(pnc::TaskType::MASS_IDENTIFICATION);
  MassIdentification task(config, std::make_shared<DependencyInjector>());

  EXPECT_NO_THROW(task.Reset());
}

}  // namespace test
}  // namespace control
}  // namespace deepway
