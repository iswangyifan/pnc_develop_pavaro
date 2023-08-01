/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "control/tasks/mpc_optimizer.h"

#include "common/file/file.h"
#include "control/common/control_gflags.h"
#include "control/common/local_view.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {

TEST(MpcOptimizerTest, ComputationTimeTest) {
  std::string gflag_config_file_path_ =
      "/deepway/src/pnc/configs/control/control.conf";
  deepway::pnc::File::GetGflagConfig(gflag_config_file_path_);

  pnc::ScenarioConfig scenario_config;
  pnc::File::GetProtoConfig(FLAGS_control_scenario_lane_follow_config_file,
                            &scenario_config);

  pnc::TaskConfig config;
  config = scenario_config.stage_config()[0].task_config()[0];
  auto injector = std::make_shared<DependencyInjector>();
  auto mpc_optimizer = std::make_shared<MpcOptimizer>(config, injector);

  bool init_status = mpc_optimizer->Init(config);
  EXPECT_TRUE(init_status);

  deepway::planning::ADCTrajectory trajectory;
  deepway::pnc::Localization localization;
  deepway::pnc::Chassis chassis;

  pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
      "adc_trajectory.pb.txt",
      &trajectory);
  pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/"
      "localization.pb.txt",
      &localization);
  pnc::File::GetProtoConfig(
      "/deepway/src/pnc/control/tasks/mpc_optimizer_test_data/chassis.pb.txt",
      &chassis);

  LocalView local_view;

  local_view.trajectory =
      std::make_shared<deepway::planning::ADCTrajectory>(trajectory);
  local_view.localization =
      std::make_shared<deepway::pnc::Localization>(localization);
  deepway::pnc::ChassisInfo chassis_info;
  local_view.chassis = std::make_shared<deepway::pnc::Chassis>(chassis);
  local_view.chassis_info =
      std::make_shared<deepway::pnc::ChassisInfo>(chassis_info);

  pnc::TruckStateProvider::Update(*(local_view.localization.get()),
                                  *(local_view.chassis_info.get()),
                                  *(local_view.trailer_detection.get()));

  ControlCommand control_command;

  AINFO << "Execute Test";
  bool solve_status = mpc_optimizer->Execute(local_view, &control_command);

  EXPECT_TRUE(solve_status);
}

}  // namespace control
}  // namespace deepway
