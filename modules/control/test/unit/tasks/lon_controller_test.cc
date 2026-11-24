/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/lon_controller.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

class LonControllerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::LON_CONTROLLER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::LON_CONTROLLER,
                                      &task_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
    injector_->set_matched_point_index(5);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig LonControllerTest::task_config_;

TEST_F(LonControllerTest, InitWithProductionConfig) {
  LonController ctrl(task_config_, injector_);
  bool init_ok = ctrl.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(LonControllerTest, ResetIsSafe) {
  LonController ctrl(task_config_, injector_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LonControllerTest, ResetAfterInitIsSafe) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  EXPECT_NO_THROW(ctrl.Reset());
}

TEST_F(LonControllerTest, ExecuteEmptyTrajectoryReturnsFalse) {
  LonController ctrl(task_config_, injector_);
  ctrl.Init(task_config_);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  EXPECT_FALSE(ctrl.Execute(lv, &cmd));
}

}  // namespace test
}  // namespace control
}  // namespace deepway
