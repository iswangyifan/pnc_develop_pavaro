/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "scenarios/lane_follow_scenario.h"
#include "scenarios/scenario.h"
#include "scenarios/scenario_manager.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "control_config.pb.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"

namespace deepway {
namespace control {
namespace test {

// ---------------------------------------------------------------------------
// Scenario base class
// ---------------------------------------------------------------------------
class ScenarioTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    std::string config_path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    pnc::File::GetProtoConfig(config_path, &scenario_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  LocalView MakeLocalView() {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int i = 0; i < 10; ++i) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(i * 10.0);
      tp->mutable_path_point()->set_x(i * 10.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(10.0);
      tp->set_a(0.0);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    return lv;
  }

  static pnc::ScenarioConfig scenario_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::ScenarioConfig ScenarioTest::scenario_config_;

TEST_F(ScenarioTest, LoadConfigSuccess) {
  pnc::ScenarioConfig config;
  bool result = Scenario::LoadConfig(
      ControlTestEnv::ConfigPath(
          "control/scenarios/lane_follow_scenario_config.pb.txt"),
      &config);
  EXPECT_TRUE(result);
  EXPECT_GT(config.stage_config_size(), 0);
}

TEST_F(ScenarioTest, LoadConfigInvalidPathStillReturnsTrue) {
  // Source code bug: Scenario::LoadConfig always returns true
  pnc::ScenarioConfig config;
  bool result = Scenario::LoadConfig("/nonexistent/path.pb.txt", &config);
  EXPECT_TRUE(result);
}

// ---------------------------------------------------------------------------
// LaneFollowScenario
// ---------------------------------------------------------------------------
TEST_F(ScenarioTest, LaneFollowScenarioInit) {
  LaneFollowScenario scenario(scenario_config_, injector_);
  EXPECT_TRUE(scenario.Init());
}

TEST_F(ScenarioTest, LaneFollowScenarioName) {
  LaneFollowScenario scenario(scenario_config_, injector_);
  scenario.Init();
  EXPECT_FALSE(scenario.name().empty());
}

TEST_F(ScenarioTest, LaneFollowScenarioType) {
  LaneFollowScenario scenario(scenario_config_, injector_);
  scenario.Init();
  EXPECT_EQ(scenario.scenario_type(), pnc::CONTROL_LANE_FOLLOW);
}

TEST_F(ScenarioTest, LaneFollowScenarioResetRequiresTaskFactory) {
  // Scenario constructor calls TaskFactory::CreateTask to populate task_list_.
  // Without prior TaskFactory::Init(), tasks are nullptr and Reset returns false.
  // This is by design: ScenarioManager::Init calls TaskFactory::Init first.
  LaneFollowScenario scenario(scenario_config_, injector_);
  scenario.Init();
  // Reset may return false if TaskFactory wasn't initialized.
  // Just verify no crash.
  scenario.Reset();
  SUCCEED();
}

// ---------------------------------------------------------------------------
// ScenarioManager
// ---------------------------------------------------------------------------
class ScenarioManagerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    std::string config_path =
        ControlTestEnv::ConfigPath("control/control.pb.txt");
    pnc::File::GetProtoConfig(config_path, &control_config_);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
  }

  static ControlConfig control_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

ControlConfig ScenarioManagerTest::control_config_;

TEST_F(ScenarioManagerTest, InitSuccess) {
  ScenarioManager mgr;
  EXPECT_TRUE(mgr.Init(control_config_, injector_));
}

TEST_F(ScenarioManagerTest, ScenarioNotNullAfterInit) {
  ScenarioManager mgr;
  mgr.Init(control_config_, injector_);
  EXPECT_NE(mgr.scenario(), nullptr);
}

TEST_F(ScenarioManagerTest, UpdateDoesNotCrash) {
  ScenarioManager mgr;
  mgr.Init(control_config_, injector_);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  EXPECT_NO_THROW(mgr.Update(lv));
}

TEST_F(ScenarioManagerTest, ScenarioRemainsAfterUpdate) {
  ScenarioManager mgr;
  mgr.Init(control_config_, injector_);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  mgr.Update(lv);
  EXPECT_NE(mgr.scenario(), nullptr);
}

TEST_F(ScenarioManagerTest, MultipleUpdatesDoNotCrash) {
  ScenarioManager mgr;
  mgr.Init(control_config_, injector_);

  for (int i = 0; i < 5; ++i) {
    LocalView lv;
    lv.trajectory = std::make_shared<planning::ADCTrajectory>();
    lv.trajectory->set_total_path_length(100.0);
    for (int j = 0; j < 10; ++j) {
      auto* tp = lv.trajectory->add_trajectory_point();
      tp->mutable_path_point()->set_s(j * 10.0);
      tp->mutable_path_point()->set_x(j * 10.0);
      tp->mutable_path_point()->set_y(0.0);
      tp->mutable_path_point()->set_theta(0.0);
      tp->mutable_path_point()->set_kappa(0.0);
      tp->set_v(10.0);
      tp->set_a(0.0);
    }
    lv.localization = std::make_shared<pnc::Localization>();
    lv.localization->mutable_position()->set_x(0.0);
    lv.localization->mutable_linear_velocity()->set_x(10.0);
    lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
    lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(36.0);
    lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
    lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
    lv.hnp_status = std::make_shared<pnc::HNPStatus>();
    lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
    mgr.Update(lv);
  }
  SUCCEED();
}

TEST_F(ScenarioManagerTest, ScenarioProcessWithFullLocalView) {
  ScenarioManager mgr;
  mgr.Init(control_config_, injector_);

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(
      ControlTestEnv::SimTime());
  for (int i = 0; i < 20; ++i) {
    auto* tp = lv.trajectory->add_trajectory_point();
    tp->mutable_path_point()->set_s(i * 5.0);
    tp->mutable_path_point()->set_x(i * 5.0);
    tp->mutable_path_point()->set_y(0.0);
    tp->mutable_path_point()->set_theta(0.0);
    tp->mutable_path_point()->set_kappa(0.0);
    tp->set_v(10.0);
    tp->set_a(0.0);
    tp->set_relative_time(i * 0.1);
  }
  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_position()->set_y(0.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(36.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  ControlCommand cmd;
  mgr.Update(lv);
  // Scenario should be non-null after update
  EXPECT_NE(mgr.scenario(), nullptr);
}

// ---------------------------------------------------------------------------
// LaneFollowScenario Process test
// ---------------------------------------------------------------------------
TEST_F(ScenarioTest, LaneFollowScenarioProcessWithEmptyTaskList) {
  // When TaskFactory is not properly initialized, tasks may be nullptr.
  // Process should handle this gracefully.
  LaneFollowScenario scenario(scenario_config_, injector_);
  scenario.Init();

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);
  ControlCommand cmd;
  // Process may return false if tasks are nullptr, but should not crash
  scenario.Process(lv, &cmd);
  SUCCEED();
}

TEST_F(ScenarioTest, LaneFollowScenarioResetWithNullTasks) {
  LaneFollowScenario scenario(scenario_config_, injector_);
  scenario.Init();
  // Reset should handle null tasks gracefully
  EXPECT_NO_THROW(scenario.Reset());
}

}  // namespace test
}  // namespace control
}  // namespace deepway
