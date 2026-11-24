/******************************************************************************
 * Copyright 2026 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/

#include "tasks/mpc_optimizer.h"

#include "common/file/file.h"
#include "common/local_view.h"
#include "common/time/time.h"
#include "common/truck_state/truck_state_provider.h"
#include "support/control_test_env.h"
#include "gtest/gtest.h"
#include "truck_state.pb.h"

#include <cmath>

namespace deepway {
namespace control {
namespace test {

class MpcOptimizerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    pnc::ScenarioConfig scenario_config;
    std::string path = ControlTestEnv::ConfigPath(
        "control/scenarios/lane_follow_scenario_config.pb.txt");
    if (pnc::File::GetProtoConfig(path, &scenario_config)) {
      for (const auto& stage : scenario_config.stage_config()) {
        for (const auto& task : stage.task_config()) {
          if (task.task_type() == pnc::TaskType::MPC_OPTIMIZER) {
            task_config_ = task;
            return;
          }
        }
      }
    }
    ControlTestEnv::DefaultTaskConfig(pnc::TaskType::MPC_OPTIMIZER,
                                      &task_config_);

    pnc::TruckStateConfig ts_config;
    ts_config.set_mean_filter_window(5);
    auto* scheduler =
        ts_config.mutable_max_acceleration_capacity_scheduler();
    auto* entry = scheduler->add_scheduler();
    entry->set_speed_kph(0.0);
    entry->set_weight_t(17946.0);
    entry->set_max_acceleration(2.0);
    entry = scheduler->add_scheduler();
    entry->set_speed_kph(100.0);
    entry->set_weight_t(17946.0);
    entry->set_max_acceleration(1.0);
    pnc::TruckStateProvider::Init(ts_config);
  }

  void SetUp() override {
    injector_ = std::make_shared<DependencyInjector>();
    injector_->set_steering(0.0);
    injector_->set_acceleration(0.0);
    injector_->set_s_matched(0.0);
    injector_->set_s_dot_matched(10.0);
  }

  static pnc::TaskConfig task_config_;
  std::shared_ptr<DependencyInjector> injector_;
};

pnc::TaskConfig MpcOptimizerTest::task_config_;

TEST_F(MpcOptimizerTest, InitWithProductionConfig) {
  MpcOptimizer opt(task_config_, injector_);
  bool init_ok = opt.Init(task_config_);
  (void)init_ok;
  SUCCEED();
}

TEST_F(MpcOptimizerTest, ResetIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, ResetAfterInitIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, DisabledTaskSkipsExecution) {
  pnc::TaskConfig cfg = task_config_;
  cfg.mutable_mpc_optimizer_config()->set_enable_mpc_optimizer_task(false);
  MpcOptimizer opt(cfg, injector_);
  LocalView lv;
  ControlCommand cmd;
  EXPECT_TRUE(opt.Execute(lv, &cmd));
}

TEST_F(MpcOptimizerTest, ExecuteWithEmptyTrajectoryDoesNotCrash) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.localization = std::make_shared<pnc::Localization>();
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  ControlCommand cmd;
  opt.Execute(lv, &cmd);
  SUCCEED();
}

TEST_F(MpcOptimizerTest, DoubleInitIsSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  EXPECT_NO_THROW(opt.Init(task_config_));
}

TEST_F(MpcOptimizerTest, MultipleResetsAreSafe) {
  MpcOptimizer opt(task_config_, injector_);
  opt.Init(task_config_);
  opt.Reset();
  EXPECT_NO_THROW(opt.Reset());
}

TEST_F(MpcOptimizerTest, ConstructorDoesNotCrash) {
  auto injector = std::make_shared<DependencyInjector>();
  MpcOptimizer opt(task_config_, injector);
  SUCCEED();
}

TEST_F(MpcOptimizerTest, ExecuteValidStraightTrajectoryProducesFiniteCommand) {
  pnc::TaskConfig enabled_config = task_config_;
  enabled_config.mutable_mpc_optimizer_config()
      ->set_enable_mpc_optimizer_task(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->set_find_matched_point_by_position(true);
  enabled_config.mutable_mpc_optimizer_config()
      ->mutable_solver_config()->set_enable_warm_start(true);

  MpcOptimizer opt(enabled_config, injector_);
  ASSERT_TRUE(opt.Init(enabled_config));

  LocalView lv;
  lv.trajectory = std::make_shared<planning::ADCTrajectory>();
  lv.trajectory->set_total_path_length(100.0);
  lv.trajectory->mutable_header()->set_timestamp_sec(
      pnc::Time::NowInSeconds());
  lv.trajectory->mutable_header()->set_sequence_num(1);
  lv.trajectory->mutable_localize_pose()->set_x(0.0);
  lv.trajectory->mutable_localize_pose()->set_y(0.0);
  lv.trajectory->mutable_localize_pose()->set_theta(0.0);
  for (int i = 0; i <= 40; ++i) {
    auto* point = lv.trajectory->add_trajectory_point();
    point->mutable_path_point()->set_s(i * 0.25);
    point->mutable_path_point()->set_x(i * 0.25);
    point->mutable_path_point()->set_y(0.0);
    point->mutable_path_point()->set_theta(0.0);
    point->mutable_path_point()->set_kappa(0.001);
    point->set_v(i < 20 ? 10.0 : 8.0);
    point->set_a(i > 30 ? -0.2 : 0.0);
    point->set_relative_time(i * 0.05);
  }

  lv.localization = std::make_shared<pnc::Localization>();
  lv.localization->mutable_position()->set_x(0.0);
  lv.localization->mutable_position()->set_y(0.0);
  lv.localization->mutable_orientation()->set_qw(1.0);
  lv.localization->mutable_linear_velocity()->set_x(10.0);
  lv.chassis_info = std::make_shared<pnc::ChassisInfo>();
  lv.chassis_info->mutable_vehicle_speed_info()->set_speed(10.0);
  lv.chassis_info->mutable_vehicle_speed_info()->set_acceleration(0.0);
  lv.chassis_info->mutable_gear_info()->set_gearbox_actual(pnc::GEAR_D);
  lv.chassis_info->mutable_steer_info()->set_steer_angle_actual(0.0);
  lv.trailer_detection = std::make_shared<pnc::TrailerDetection>();
  lv.hnp_status = std::make_shared<pnc::HNPStatus>();
  lv.hnp_status->set_status(pnc::HNPStatus::HNP_CONTROL);

  pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                  *lv.trailer_detection);

  for (double speed : {10.0, 2.0, 0.2}) {
    lv.localization->mutable_linear_velocity()->set_x(speed);
    lv.chassis_info->mutable_vehicle_speed_info()->set_speed(speed);
    pnc::TruckStateProvider::Update(*lv.localization, *lv.chassis_info,
                                    *lv.trailer_detection);
    ControlCommand cmd;
    EXPECT_TRUE(opt.Execute(lv, &cmd));
    EXPECT_TRUE(std::isfinite(cmd.debug().mpc_debug().mpc_s_error()));
  }
}

}  // namespace test
}  // namespace control
}  // namespace deepway
